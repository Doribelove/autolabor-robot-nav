"""Ground the fixed sweeper operation in user text, independently of model output.

This validates only device intent. Qwen still builds the full ordered plan and
the existing task/coordinate validators retain their own responsibilities.
"""
import math
import re
import unicodedata

from sweeper_mcp.navigation_grounding import NUMBER, number


SWEEP_DEVICE_TOOLS = {"start_sweep_device", "stop_sweep_device"}
_DEVICE = r"(?:清扫装置|清扫机构|扫地装置|清扫盘|刷盘|转盘|扫盘|拉杆|推杆|伸缩杆)"
_ASSEMBLY = r"(?:清扫装置|清扫机构|扫地装置)"
_BRUSH = r"(?:清扫盘|刷盘|转盘|扫盘)"
_ROD = r"(?:拉杆|推杆|伸缩杆)"
_START = r"(?:启动|开启|打开|开动|转动|转起来|转起来吧|运转)"
_STOP = r"(?:停止|关闭|关掉|停掉|停下)"
_NEGATIVE = r"(?:不要|不用|不必|无需|禁止|别|不)"


def _request(text):
    """Return ordered (character offset, tool) intents and unsupported reason."""
    value = unicodedata.normalize("NFKC", str(text or "")).lower()
    if not re.search(_DEVICE, value):
        return [], ""
    # A negated operation cannot be silently replaced by the fixed composite.
    if re.search(_NEGATIVE + r"[^，,。；;\n]{0,12}(?:伸出|伸杆|延伸|启动|开启|打开|转动)", value):
        return [], "用户限制了装置动作；当前启动工具固定为转盘加伸杆3秒，不能省略或改变。"
    positive = re.sub(_NEGATIVE + r"(?:自动)?(?:收杆|收回|缩回|回缩|收起)(?:" + _ROD + r")?", "", value)
    if re.search(r"收杆|收回|缩回|回缩|收起", positive):
        return [], "当前清扫装置工具不支持收杆，停止装置仅关闭清扫盘。"
    if re.search(r"(?:如果|若|除非|等到).{0,24}" + _DEVICE, value):
        return [], "装置条件控制未封装，不能将条件动作改成无条件启动。"
    # Durations belong to rod clauses only; unrelated navigation time is not
    # used as an actuator argument. Arabic and spoken Chinese share conversion.
    for clause in re.split(r"[，,。；;\n]", value):
        if not re.search(_ROD + r"|伸杆|伸出|" + _ASSEMBLY, clause):
            continue
        duration_pattern = r"(" + NUMBER + r")\s*(秒钟|秒|s(?:ec(?:onds?)?)?|分钟|min(?:utes?)?)(?![a-z])"
        for match in re.finditer(duration_pattern, clause):
            duration = number(match[1]) * (60 if match[2].startswith(("分", "min")) else 1)
            if not math.isclose(duration, 3., rel_tol=0, abs_tol=1e-9):
                return [], "拉杆动作固定为3秒，不能将用户指定的其他时长改成3秒。"
        if re.search(r"秒|分钟|小时|一会|很久|半天|\b(?:ms|sec|seconds?|min|minutes?)\b",
                     re.sub(duration_pattern, "", clause)):
            return [], "拉杆时长无法表达为固定3秒，不能忽略用户的时长要求。"
    intents = []
    for match in re.finditer(_STOP + r"\s*(?:一下|这个|一下这个|一下该|该|把)?\s*" + _DEVICE +
                             r"|" + _DEVICE + r"\s*(?:给我|给它)?\s*" + _STOP, value):
        if re.search(_NEGATIVE + r"\s*$", value[max(0, match.start()-5):match.start()]):
            return [], "用户否定了装置停止动作，不能执行该停止步骤。"
        if re.search(_ROD, match.group()):
            return [], "当前接口不能中断已发出的3秒伸杆脉冲。"
        intents.append((match.start(), "stop_sweep_device"))
    starts = list(re.finditer(_START + r"\s*(?:一下|这个|一下这个|该)?\s*" + _ASSEMBLY +
                              r"|" + _ASSEMBLY + r"\s*(?:给我|给它)?\s*" + _START, value))
    intents.extend((match.start(), "start_sweep_device") for match in starts)
    brush = list(re.finditer(_START + r"\s*(?:一下|这个)?\s*" + _BRUSH +
                             r"|" + _BRUSH + r"\s*(?:开始|给我|给它)?\s*" + _START, value))
    if re.search(_BRUSH + r"\s*(?:持续)?(?:转动|运转|转)?\s*" + NUMBER + r"\s*(?:秒|分钟|s\b)", value):
        return [], "当前组合启动后清扫盘持续转动，不能忽略用户指定的转盘运行时长。"
    rod = re.search(_ROD + r"\s*(?:向外|往外)?\s*(?:伸出|伸展|延伸)|(?:伸出|延伸)\s*" + _ROD + r"|伸杆", value)
    if brush and not rod:
        return [], "只转清扫盘不能用组合启动替代；组合启动会同时伸杆3秒。"
    if rod and not brush and not starts:
        return [], "单独伸杆不能用组合启动替代；组合启动同时转动清扫盘。"
    if brush and rod and not starts:
        intents.append((min(brush[0].start(), rod.start()), "start_sweep_device"))
    return sorted(intents), ""


def sweep_device_error(plan, text):
    """Reject invented, omitted, reordered or unrepresentable device actions."""
    steps = plan.get("steps", [])
    if not steps and plan.get("needs_clarification"):
        return ""
    expected, error = _request(text)
    if error:
        return error
    actual = [step["tool"] for step in steps if step["tool"] in SWEEP_DEVICE_TOOLS]
    wanted = [tool for _, tool in expected]
    if actual != wanted:
        return "装置启停必须来自用户明确要求并保留顺序；普通导航或清扫不能隐式启动装置，明确的装置动作也不能省略。"
    if expected:
        # Validate the ordering of explicit neighbouring tasks as well, so a
        # model cannot move device startup past the requested forward drive.
        # Numeric validity and unsupported references remain the navigation
        # validator's job. Only compare unambiguous one-to-one task spans.
        value = unicodedata.normalize("NFKC", str(text or "")).lower()
        task_patterns = {
            "navigate_relative": r"(?:向前|往前|前进|向后|往后|后退|倒退|向左|往左|左移|向右|往右|右移)\s*(?:移动|行驶|走|挪动|挪)?\s*" + NUMBER + r"\s*(?:米|厘米|毫米|公分|m\b|cm\b|mm\b)",
            "start_relative_coverage": r"(?:清扫|打扫|清理|清洁)\s*(?:正前方|前方|前面|面前)",
            "return_to_coverage_start": r"(?:返回|回到|回去|回).{0,8}(?:起点|出发点|原地|原位|这里|这儿|当前位置)|做完回来|然后回来",
        }
        ordered = list(expected)
        included = set(SWEEP_DEVICE_TOOLS)
        for name, pattern in task_patterns.items():
            spans = list(re.finditer(pattern, value))
            if spans and len(spans) == sum(step["tool"] == name for step in steps):
                ordered.extend((match.start(), name) for match in spans)
                included.add(name)
        if [step["tool"] for step in steps if step["tool"] in included] != [name for _, name in sorted(ordered)]:
            return "清扫装置与导航/覆盖的先后顺序必须保留用户原话，不能提前行驶或延后启动装置。"
    return ""
