# -*- coding: utf-8 -*-
"""Strict MCP tool catalogue for the indoor J6M robot.

The cloud model chooses tools, but every argument is checked locally and every
mutating tool requires the private capability owned by the authorised Qt AI
session.  No tool writes ``/cmd_vel`` directly.
"""

import hmac
import math


class ToolResult:
    def __init__(self, text, is_error=False):
        self.text = text
        self.is_error = bool(is_error)

    def __repr__(self):
        return "ToolResult(is_error=%s, text=%s)" % (
            self.is_error, self.text[:60])


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def validate_arguments(arguments, schema, path="arguments"):
    """Validate the JSON-schema subset used by this package."""
    expected = schema.get("type")
    if expected == "object":
        if not isinstance(arguments, dict):
            return "%s 必须是对象" % path
        properties = schema.get("properties", {})
        missing = [key for key in schema.get("required", [])
                   if key not in arguments]
        if missing:
            return "缺少必填参数: %s" % ", ".join(missing)
        if schema.get("additionalProperties") is False:
            extra = sorted(set(arguments) - set(properties))
            if extra:
                return "存在未定义参数: %s" % ", ".join(extra)
        for key, value in arguments.items():
            if key not in properties:
                continue
            error = validate_arguments(value, properties[key],
                                       "%s.%s" % (path, key))
            if error:
                return error
        return None
    if expected == "array":
        if not isinstance(arguments, list):
            return "%s 必须是数组" % path
        if len(arguments) < schema.get("minItems", 0):
            return "%s 数量不能少于 %d" % (path, schema["minItems"])
        if "maxItems" in schema and len(arguments) > schema["maxItems"]:
            return "%s 数量不能超过 %d" % (path, schema["maxItems"])
        if schema.get("uniqueItems"):
            try:
                unique = len(set(arguments)) == len(arguments)
            except TypeError:
                unique = False
            if not unique:
                return "%s 不能包含重复项" % path
        item_schema = schema.get("items", {})
        for index, item in enumerate(arguments):
            error = validate_arguments(item, item_schema,
                                       "%s[%d]" % (path, index))
            if error:
                return error
        return None
    if expected == "string":
        if not isinstance(arguments, str):
            return "%s 必须是字符串" % path
        if len(arguments.strip()) < schema.get("minLength", 0):
            return "%s 不能为空" % path
    elif expected == "boolean":
        if not isinstance(arguments, bool):
            return "%s 必须是布尔值" % path
    elif expected in ("number", "integer"):
        if not _is_number(arguments):
            return "%s 必须是数值" % path
        if expected == "integer" and int(arguments) != arguments:
            return "%s 必须是整数" % path
        if not math.isfinite(float(arguments)):
            return "%s 必须是有限数值" % path
        if "minimum" in schema and arguments < schema["minimum"]:
            return "%s 不能小于 %s" % (path, schema["minimum"])
        if "maximum" in schema and arguments > schema["maximum"]:
            return "%s 不能大于 %s" % (path, schema["maximum"])
    enum = schema.get("enum")
    if enum is not None and arguments not in enum:
        return "%s 必须是 %s 之一" % (path, ", ".join(map(str, enum)))
    return None


class Tool:
    def __init__(self, name, title, description, input_schema, handler,
                 mutating=False):
        self.name = name
        self.title = title
        self.description = description
        self.input_schema = input_schema
        self.handler = handler
        self.mutating = bool(mutating)

    def schema_dict(self):
        result = {
            "name": self.name,
            "description": self.description,
            "inputSchema": self.input_schema,
        }
        if self.title:
            result["title"] = self.title
        return result

    def run(self, arguments, authorised=False):
        error = validate_arguments(arguments, self.input_schema)
        if error:
            return ToolResult(error, True)
        if self.mutating and not authorised:
            return ToolResult(
                "AI 控制授权未生效；该 MCP 工具只允许当前 Qt 授权会话调用。",
                True,
            )
        try:
            result = self.handler(arguments)
        except Exception as exc:
            return ToolResult("工具执行异常: %s" % exc, True)
        return result if isinstance(result, ToolResult) else ToolResult(str(result))


class ToolRegistry:
    def __init__(self, control_token=""):
        self._tools = {}
        self._control_token = control_token or ""

    def register(self, tool):
        self._tools[tool.name] = tool

    def get(self, name):
        return self._tools.get(name)

    def schemas(self):
        return [tool.schema_dict() for tool in self._tools.values()]

    def is_authorised(self, token):
        return bool(self._control_token and token and hmac.compare_digest(
            self._control_token, token))


EMPTY_SCHEMA = {
    "type": "object", "properties": {}, "additionalProperties": False,
}


TOOL_SPECS = [
    {
        "name": "start_sweep_device", "title": "启动清扫装置",
        "description": "组合启盘及伸杆；extend_seconds可选2或3，默认3。等待同一run_id的ON结果；ON表示电机回读和定时指令结束，不是杆位置反馈。前方区域自动周期由执行器展开，模型仍提交区域覆盖与返回两个高层步骤。",
        "mutating": True, "inputSchema": {"type":"object","properties":{"extend_seconds":{"type":"integer","enum":[2,3]}},"additionalProperties":False},
    },
    {
        "name": "stop_sweep_device", "title": "停止清扫装置",
        "description": "关闭清扫盘，不收杆。与启动操作串行排队，不能中断已经发出的3秒伸杆脉冲；等待同一run_id的OFF电机回读。",
        "mutating": True, "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name":"retract_sweep_device","title":"收回清扫杆",
        "description":"按定时脉冲收杆，duration_s为2或3秒。自动区域周期在关盘回读完成后调用；不切换电机。",
        "mutating":True,"inputSchema":{"type":"object","properties":{"duration_s":{"type":"integer","enum":[2,3]}},"required":["duration_s"],"additionalProperties":False},
    },
    {
        "name":"prepare_relative_coverage","title":"固定首帧覆盖路线和返回点",
        "description":"自动区域周期的准备步骤，按当前真实定位固定车前长宽、清扫线和转场端点，仅发布预览，不发车；随后同一任务start_relative_coverage复用此起点。",
        "mutating":True,"inputSchema":{"type":"object","properties":{
            "width_m":{"type":"number","minimum":0.65,"maximum":10},
            "length_m":{"type":"number","minimum":1,"maximum":30}},
            "required":["width_m","length_m"],"additionalProperties":False},
    },
    {
        "name": "get_sweep_device_status", "title": "查询清扫装置状态",
        "description": "只读获取最近一次装置操作的缓存快照：run_id、状态和原始command_result。不会实时查询硬件；电机回读是该次操作记录，不是实时杆位置。",
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "start_relative_coverage", "title": "清扫前方矩形区域",
        "description": "首帧车位作为矩形右下角，向前为长边、向左为宽边；默认每趟规划宽度1米、间距1米，1米宽区域只走一条线，交替朝向，按普通导航自动选择前后档换行。清扫、转场、返回均由混合A*结合车体和实时障碍规划，IGO跟随，端部允许框外转场。支持有图/无图定位并保留首帧起点。等待全部覆盖及转场完成。标准覆盖加返回语音由本地展开装置周期，模型仅提交高层两步。",
        "mutating": True,
        "inputSchema": {"type":"object","properties":{
            "width_m":{"type":"number","minimum":0.65,"maximum":10},
            "length_m":{"type":"number","minimum":1,"maximum":30}},
            "required":["width_m","length_m"],"additionalProperties":False},
    },
    {"name":"return_to_coverage_start","title":"返回本次覆盖起点",
     "description":"仅在同一AI任务的start_relative_coverage完成后返回其记录起点，沿用该定位坐标系。",
     "mutating":True,"inputSchema":EMPTY_SCHEMA},
    {"name":"get_relative_coverage_status","title":"查询前方区域任务",
     "description":"查询本次前方矩形覆盖及返回状态。","inputSchema":EMPTY_SCHEMA},
    {"name":"cancel_relative_coverage","title":"取消本次前方区域任务",
     "description":"按本AI会话记录的任务编号取消覆盖或返回，不取消其他任务。",
     "mutating":True,"inputSchema":EMPTY_SCHEMA},
    {
        "name": "get_robot_status",
        "title": "查询机器人状态",
        "description": "查询电量、急停、定位、位姿、导航所有者和安全门；不改变机器人。",
        "inputSchema": {
            "type": "object",
            "properties": {"capture_map_pose": {"type": "boolean"}},
            "additionalProperties": False,
        },
    },
    {
        "name": "get_navigation_status",
        "title": "查询导航状态",
        "description": "查询 AI 当前关联 goal ID 的 move_base 状态；不以历史最新目标代替。",
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "list_saved_coverage_regions",
        "title": "列出已保存清扫区域",
        "description": "列出与当前静态地图摘要严格匹配的已审核区域名称和 UUID。",
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "get_coverage_status",
        "title": "查询覆盖清扫状态",
        "description": "查询 J6M 覆盖管理器状态、批次、区域和安全门。",
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "get_visual_servo_status",
        "title": "查询视觉伺服状态",
        "description": "查询 FOD 模式仲裁与视觉伺服状态；定点清扫在本项目中即该功能。",
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "navigate_relative",
        "title": "车体相对导航",
        "description": (
            "相对车辆当前朝向导航。forward_m 正值向前，left_m 正值向左，"
            "delta_yaw_deg 正值逆时针；未明确转角时省略此参数，到点朝向不限。仍由 move_base/TEB 和现有安全链执行。"
        ),
        "mutating": True,
        "inputSchema": {
            "type": "object",
            "properties": {
                "forward_m": {"type": "number", "minimum": -30.0, "maximum": 30.0},
                "left_m": {"type": "number", "minimum": -30.0, "maximum": 30.0},
                "delta_yaw_deg": {"type": "number", "minimum": -180.0, "maximum": 180.0},
            },
            "required": ["forward_m", "left_m"],
            "additionalProperties": False,
        },
    },
    {
        "name": "navigate_map_pose",
        "title": "地图绝对位姿导航",
        "description": (
            "导航到用户明确指定或本轮可信位置快照提供的 map 绝对 x/y 点位；只有明确要求朝向时填写 yaw_deg，否则省略，最终朝向不限。不能把模糊区域名转换成点；只有三维 ICP LOCALIZED、"
            "锁存静态地图与覆盖管理器地图摘要一致，且目标位于空闲栅格时可用。"
        ),
        "mutating": True,
        "inputSchema": {
            "type": "object",
            "properties": {
                "x_m": {"type": "number"},
                "y_m": {"type": "number"},
                "yaw_deg": {"type": "number", "minimum": -180.0, "maximum": 180.0},
                "expected_map_digest": {"type": "string", "minLength": 64},
            },
            "required": ["x_m", "y_m"],
            "additionalProperties": False,
        },
    },
    {
        "name": "cancel_navigation",
        "title": "取消普通导航",
        "description": (
            "只显式取消当前 AI 会话持有的普通 move_base GoalID；"
            "不会取消 Qt 手工目标，也不会用取消全部目标破坏覆盖任务。"
        ),
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "start_spot_cleaning",
        "title": "启动视觉定点清扫",
        "description": (
            "请求启动现有 FOD 视觉伺服；适用于‘查看/搜索周围垃圾，有垃圾就清扫’。"
            "目标检测与是否满足接管条件由该能力内部完成，不需要大模型构造条件分支；"
            "原始 tools/call 只确认接管，"
            "AI 执行器随后轮询到完成。不控制主刷、边刷、风机或喷淋。"
        ),
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "stop_spot_cleaning",
        "title": "停止视觉定点清扫",
        "description": "退出 FOD 视觉伺服并恢复普通导航安全链。",
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "start_coverage_cleaning",
        "title": "启动已保存区域覆盖清扫",
        "description": (
            "按顺序清扫一个或多个 Qt 已保存区域，包含从当前位置到区域清扫入口的入场规划，"
            "‘去某区域在那里清扫’直接调用本工具，不额外拆导航。只能使用当前地图中的精确名称或 UUID，"
            "用户口语可由云端结合每次动态查询的完整区域目录做通用语义匹配；"
            "不能由模型临时生成多边形。未显式提供的规划参数使用 Qt 清扫页当前即时"
            "保存的整组规划参数。"
        ),
        "mutating": True,
        "inputSchema": {
            "type": "object",
            "properties": {
                "regions": {
                    "type": "array", "items": {"type": "string", "minLength": 1},
                    "minItems": 1, "maxItems": 20, "uniqueItems": True,
                },
                "operation_width_m": {
                    "type": "number", "minimum": 0.30, "maximum": 3.00,
                    "description": "省略时使用 Qt 当前清扫宽度。",
                },
                "overlap_percent": {
                    "type": "number", "minimum": 0.0, "maximum": 50.0,
                    "description": "省略时使用 Qt 当前重叠率。",
                },
                "max_speed_mps": {
                    "type": "number", "minimum": 0.10, "maximum": 1.60,
                    "description": "省略时使用 Qt 当前最大前进速度。",
                },
                "allow_reverse_transit": {
                    "type": "boolean",
                    "description": "省略时使用 Qt 当前允许倒车选项。",
                },
                "reverse_speed_mps": {
                    "type": "number", "minimum": 0.05, "maximum": 0.80,
                    "description": "省略时使用 Qt 当前最大倒车速度。",
                },
                "max_angular_speed_rps": {
                    "type": "number", "minimum": 0.10, "maximum": 1.00,
                    "description": "省略时使用 Qt 当前最大角速度。",
                },
                "linear_accel_mps2": {
                    "type": "number", "minimum": 0.10, "maximum": 2.00,
                    "description": "省略时使用 Qt 当前最大线加速度。",
                },
                "angular_accel_rps2": {
                    "type": "number", "minimum": 0.10, "maximum": 1.00,
                    "description": "省略时使用 Qt 当前最大角加速度。",
                },
                "direction_change_penalty_sec": {
                    "type": "number", "minimum": 0.0, "maximum": 30.0,
                    "description": "省略时使用 Qt 当前换向附加时间。",
                },
                "segment_handoff_penalty_sec": {
                    "type": "number", "minimum": 0.0, "maximum": 30.0,
                    "description": "省略时使用 Qt 当前分段交接附加时间。",
                },
                "transit_replan_period_sec": {
                    "type": "number", "minimum": 1.0, "maximum": 10.0,
                    "description": "省略时使用 Qt 当前清扫线间转场重规划间隔。",
                },
            },
            "required": ["regions"],
            "additionalProperties": False,
        },
    },
    {
        "name": "pause_coverage",
        "title": "暂停覆盖清扫",
        "description": "暂停当前覆盖任务并保持权威覆盖状态。",
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "resume_coverage",
        "title": "恢复覆盖清扫",
        "description": "在安全门重新核验后恢复当前覆盖任务。",
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "skip_coverage_region",
        "title": "跳过当前覆盖区域",
        "description": "跳过批次中的当前区域并进入下一个已审核区域。",
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
    {
        "name": "cancel_coverage",
        "title": "取消覆盖清扫",
        "description": "取消整个当前覆盖任务或区域队列。",
        "mutating": True,
        "inputSchema": EMPTY_SCHEMA,
    },
]


def build_registry(backend, control_token=""):
    registry = ToolRegistry(control_token=control_token)
    for spec in TOOL_SPECS:
        name = spec["name"]

        def _make(name_):
            return lambda args: getattr(backend, name_)(**args)

        registry.register(Tool(
            name=name,
            title=spec.get("title", ""),
            description=spec["description"],
            input_schema=spec["inputSchema"],
            handler=_make(name),
            mutating=spec.get("mutating", False),
        ))
    return registry
