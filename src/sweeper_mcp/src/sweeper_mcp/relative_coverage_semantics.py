"""Validate user-provided rectangle dimensions; Qwen still constructs the plan."""
import math
import re
import unicodedata
from sweeper_mcp.navigation_grounding import NUMBER, number

RELATIVE_TOOLS={'start_relative_coverage','return_to_coverage_start'}


def front_request(text):
    value=unicodedata.normalize('NFKC',text).lower()
    if not re.search(r'清扫|打扫|清理|清洁',value) or not re.search(r'正前方|前方|前面|面前',value):
        return None
    if re.search(r'左前|右前|后方|后面',value):
        return None
    width=re.search(r'宽(?:度|为|是)?\s*('+NUMBER+r')\s*(?:米|m)',value)
    length=re.search(r'长(?:度|为|是)?\s*('+NUMBER+r')\s*(?:米|m)',value)
    if width and length:return dict(width_m=number(width[1]),length_m=number(length[1]))
    pair=re.search(r'('+NUMBER+r')\s*(?:米|m)?\s*(?:[x×*]|乘以|乘)\s*('+NUMBER+r')\s*(?:米|m)',value)
    if pair:return dict(width_m=number(pair[1]),length_m=number(pair[2]))
    return None


def wants_return(text):
    return bool(re.search(r'(?:返回|回到|回去|回).{0,8}(?:起点|出发点|原地|原位|这里|这儿|当前位置)|做完回来|然后回来',text))


def relative_coverage_error(plan,text):
    steps=plan.get('steps',[]); tools=[s['tool'] for s in steps]
    requested=front_request(text)
    if not steps and plan.get('needs_clarification'):return ''
    if not requested:
        return '前方矩形覆盖需要明确前方、宽度和长度，不能猜尺寸或位置。' if any(t in RELATIVE_TOOLS for t in tools) else ''
    starts=[i for i,t in enumerate(tools) if t=='start_relative_coverage']
    if len(starts)!=1:return '明确尺寸的前方区域请使用一次start_relative_coverage，不使用已保存区域或点导航代替。'
    args=steps[starts[0]]['arguments']
    if not all(math.isclose(float(args.get(k,-1)),v,abs_tol=1e-6,rel_tol=0) for k,v in requested.items()):
        return '前方区域尺寸与用户不符；3×10米表示width_m=3、length_m=10。'
    returns=[i for i,t in enumerate(tools) if t=='return_to_coverage_start']
    if wants_return(text):
        if len(returns)!=1 or returns[0]<=starts[0]:
            return '必须先start_relative_coverage，完成后按用户顺序return_to_coverage_start；不得猜map坐标或省略返回。'
        between=tools[starts[0]+1:returns[0]]
        allowed={'stop_sweep_device','get_sweep_device_status','get_relative_coverage_status',
                 'get_robot_status','get_navigation_status','get_coverage_status','get_visual_servo_status'}
        if any(tool not in allowed for tool in between):
            return '覆盖与返回之间只允许用户明确要求的关闭清扫装置及状态查询，不插入其他移动或新覆盖任务。'
        if 'stop_sweep_device' in between:
            from sweeper_mcp.sweep_device_semantics import sweep_device_error
            device_error=sweep_device_error(plan,text)
            if device_error:return device_error
    elif returns:return '用户未要求返回起点，不得增加返回步骤。'
    return ''
