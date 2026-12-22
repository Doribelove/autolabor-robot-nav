"""User-configured apparatus cycle for a grounded front rectangle + return.

Qwen classifies the two high-level tasks. Only after their dimensions and order
have passed the existing validators does this fixed execution recipe expand.
"""
import copy
import re


def expand_front_cycle(plan, text):
    steps=plan.get('steps',[])
    if [s['tool'] for s in steps]!=['start_relative_coverage','return_to_coverage_start']:
        return plan
    # Explicit actuator instructions and negation retain their own semantics.
    if re.search(r'不要|不用|无需|不必|禁止|别|仅|只|清扫装置|清扫盘|刷盘|转盘|拉杆|推杆|伸杆|收杆',text):
        return plan
    result=copy.deepcopy(plan)
    dims=dict(steps[0]['arguments'])
    def step(tool,args,description):
        return dict(tool=tool,arguments=args,description=description,mutating=True)
    result['steps']=[
        step('prepare_relative_coverage',dims,'以首帧车位为角点固定向前、向左的矩形，每趟规划宽度1米、间距1米，1米宽区域只走一条线，显示转场预留区'),
        step('start_sweep_device',{'extend_seconds':2},'伸杆2秒并启动清扫盘，等待装置回执'),
        step('start_relative_coverage',dict(dims),'从角点沿长边清扫，全程混合A*规划、按普通导航自动选择前后档换行、IGO跟随避障'),
        step('stop_sweep_device',{},'覆盖完成，关闭清扫盘'),
        step('retract_sweep_device',{'duration_s':2},'收杆2秒，等待动作计时结束'),
        step('return_to_coverage_start',{},'返回首帧记录的本次起点')]
    result['front_device_cycle']=True
    result['answer']='从矩形角点沿长边出发，每趟规划宽度1米、间距1米，伸杆2秒启盘；全程混合A*自动选择前进或倒车清扫及转场，关盘收杆2秒，再按普通导航返回本次起点。'
    return result
