#!/usr/bin/env python3
"""Durable garage train -> verified float export -> nash-m HBM job.
No navigation/camera startup, production selection, or control publication.
"""
import argparse,datetime,fcntl,hashlib,json,os,shutil,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def read(p):return json.loads(Path(p).read_bytes())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,d):
 p=Path(p);tmp=p.with_suffix(p.suffix+'.tmp');tmp.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n');tmp.replace(p)
def quarantine_outputs(out, paths, stage):
 """Retain interrupted artifacts under this job; never delete or touch source data."""
 existing=[]
 for path in sorted(set(map(Path,paths)),key=lambda value:len(value.parts)):
  path.relative_to(out)
  if (path.exists() or path.is_symlink()) and not any(parent in path.parents for parent in existing):existing.append(path)
 if not existing:return None
 stamp=datetime.datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
 target=out/'failed_attempts'/(stamp+'_'+stage);target.mkdir(parents=True)
 moves=[]
 for path in existing:
  destination=target/path.relative_to(out);destination.parent.mkdir(parents=True,exist_ok=True)
  path.rename(destination);moves.append(dict(original=str(path),retained=str(destination)))
 return dict(stage=stage,directory=str(target),moved=moves)

def main():
 p=argparse.ArgumentParser();p.add_argument('--data',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--init-checkpoint',type=Path,required=True);p.add_argument('--resume',action='store_true');a=p.parse_args()
 out=a.output.resolve();data=a.data.resolve()
 out.mkdir(parents=True,exist_ok=a.resume)
 lock=(out/'pipeline.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 identity=dict(data=str(data),init_checkpoint_sha256=sha(a.init_checkpoint),data_hashes={name:sha(data/name) for name in ['manifest.json','instances_train.json','instances_val.json','instances_vehicle_val.json','instances_public_val.json']})
 state=read(out/'pipeline.json') if a.resume and (out/'pipeline.json').exists() else dict(status='starting',steps=[],started=datetime.datetime.now().astimezone().isoformat(),production_activated=False,**identity)
 if any(state.get(key)!=value for key,value in identity.items()):raise ValueError('Resume must use the same initialization and frozen dataset')
 if state.get('error'):
  state.setdefault('past_errors',[]).append(dict(error=state.pop('error'),updated=state.get('updated'),stage=state.get('status')))
 order=['train','float_reference','export','unshare','compile','inspect_hbm','board_validation','vehicle_protocol','public_protocol','garage_protocol']
 outputs={'train':[out/'train'],'float_reference':[out/'float_reference'],'export':[out/'ptq_source'],
          'unshare':[out/'ptq_unshared'],'compile':[],
          'inspect_hbm':[out/'ptq_unshared/model_info.json',out/'ptq_unshared/inspect_process.json'],
          'board_validation':[out/'candidate',out/'garage_board',out/'board_controller'],
          'vehicle_protocol':[out/'vehicle_protocol'],'public_protocol':[out/'public_protocol'],'garage_protocol':[out/'garage_protocol']}
 desktop=Path('/home/slam/Desktop/地库FCOS训练_20261114');desktop.mkdir(exist_ok=True)
 def save(stage):
  state.update(status=stage,updated=datetime.datetime.now().astimezone().isoformat());write(out/'pipeline.json',state)
  text='地库 FCOS 训练\n更新时间：'+state['updated']+'\n当前阶段：'+stage+'\n状态文件：'+str(out/'pipeline.json')+'\n训练详情：'+str(out/'train/run.json')+'\n运行日志：'+str(out/'train.log')+'\n当前生产模型未替换；导航、相机和底盘保持原状态。\n所有新标签为 AI 逐图视觉复核标注，不是用户提供的人工真值。\n地库保留拍摄段验证，另用旧104/166图检查遗忘；不使用新test选择模型。\n'
  if state.get('error'):text+='错误：'+state['error']+'\n'
  (desktop/'训练状态.txt').write_bytes(text.replace('\n','\r\n').encode('utf-8-sig'))
 def run(name,cmd,required=()):
  old=next((s for s in reversed(state['steps']) if s['name']==name and s['returncode']==0 and not s.get('invalidated')),None)
  if old and all(Path(path).is_file() and Path(path).stat().st_size>0 for path in required):return
  # The trainer owns resumable optimizer/RNG state. Other stages create immutable
  # output directories, so an interrupted attempt must be retained elsewhere first.
  index=order.index(name);affected=order[index:]
  paths=[path for stage in affected for path in outputs[stage]
         if not (stage=='train' and (out/'train/last.pt').is_file())]
  archived=quarantine_outputs(out,paths,name)
  if archived:state.setdefault('failed_attempts',[]).append(archived)
  for step in state['steps']:
   if step['name'] in affected:step['invalidated']=True
  state.pop('error',None);save(name);start=time.monotonic()
  with (out/(name+'.log')).open('a') as f:
   child=subprocess.Popen(list(map(str,cmd)),cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
   state['active_child']={'pid':child.pid,'command':list(map(str,cmd))};save(name);code=child.wait()
  state.pop('active_child',None);state['steps'].append(dict(name=name,returncode=code,elapsed_s=time.monotonic()-start))
  save(name)
  if code:raise RuntimeError(name+' returned '+str(code)+'; see '+str(out/(name+'.log')))
  if not all(Path(path).is_file() and Path(path).stat().st_size>0 for path in required):
   state['steps'][-1]['returncode']=-1;save(name);raise RuntimeError(name+' ended without required artifacts')
 def py(name,*args):return [sys.executable,ROOT/'tools/fcos_selftest'/name,*args]
 try:
  train=out/'train';cmd=py('train_garage.py','--data',data,'--output',train,'--init-checkpoint',a.init_checkpoint.resolve(),'--epochs',12,'--epoch-samples',800,'--batch-size',2,'--lr',.00002,'--garage-fraction',.5)
  if a.resume and (train/'last.pt').exists():cmd+=['--resume']
  run('train',cmd,required=[train/'run.json',train/'last.pt'])
  actual=read(train/'run.json')
  if actual['status']!='float_training_complete':raise RuntimeError('Training did not complete normally')
  best=actual.get('best_epoch')
  if best is None:
   state['decision']='No epoch met the frozen garage strict-box/fixed-threshold improvement and old-class retention policy. All epochs retained; original production model remains.';save('completed_without_eligible_improvement');return
  ck=train/('epoch_%02d.pt'%best)
  if not ck.is_file():raise RuntimeError('Selected immutable checkpoint missing')
  state['selected']={'epoch':best,'checkpoint':str(ck),'sha256':sha(ck)}
  ref=out/'float_reference';parent=out/'ptq_source';job=out/'ptq_unshared'
  run('float_reference',py('evaluate_resolution.py','--checkpoint',ck,'--data',data,'--sizes',1280,'--output',ref),required=[ref/'size_1280/comparison.json',ref/'size_1280/predictions.json'])
  run('export',py('prepare_resolution_ptq.py','--checkpoint',ck,'--data',data,'--size',1280,'--float-reference',ref/'size_1280','--target-domain','garage_20261114','--target-calibration-counts',2,2,2,8,2,0,'--output',parent),required=[parent/'compile.yaml',parent/'job.json',parent/'export/verification.json',parent/'export/fcos_selftest6.onnx'])
  run('unshare',py('prepare_unshared_fcos_ptq.py','--source-job',parent,'--output',job),required=[job/'compile.yaml',job/'job.json',job/'export/verification.json',job/'export/fcos_selftest6.onnx'])
  cfg=read(job/'compile.yaml');cfg['compiler_parameters']['optimize_level']='O0';cfg['calibration_parameters']['calibration_type']='default';write(job/'compile.yaml',cfg)
  hbm=Path(cfg['model_parameters']['working_dir'])/(cfg['model_parameters']['output_model_file_prefix']+'.hbm')
  run('compile',py('oe391_run.py','--engine','box64','--preload-mode','full','--timeout',28800,'--cwd',job,'--report',job/'process.json','--',ROOT/'tools/fcos_selftest/compile_optimized.py','--config',job/'compile.yaml','--verification',job/'export/verification.json'),required=[job/'process.json',hbm])
  hbm=Path(cfg['model_parameters']['working_dir'])/(cfg['model_parameters']['output_model_file_prefix']+'.hbm')
  if read(job/'process.json')['returncode'] or not hbm.is_file() or hbm.stat().st_size==0:raise RuntimeError('No completed HBM artifact')
  run('inspect_hbm',py('oe391_run.py','--engine','box64','--preload-mode','minimal','--timeout',180,'--cwd',job,'--report',job/'inspect_process.json','--',ROOT/'tools/fcos_selftest/inspect_hbm.py','--model',hbm,'--output',job/'model_info.json'),required=[job/'model_info.json'])
  info=read(job/'model_info.json')
  if info['sha256']!=sha(hbm) or info['march']!='nash-m':raise RuntimeError('HBM target/hash mismatch')
  state['hbm']={'path':str(hbm),'sha256':sha(hbm),'bytes':hbm.stat().st_size};save('compiled_waiting_for_board_validation')
  check=subprocess.run(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100','true'],capture_output=True,text=True,timeout=15)
  if check.returncode:
   state['board_unavailable']=check.stderr.strip();save('compiled_waiting_for_board_connection');return
  # Existing validator stages a private temporary model; it never changes the active profile.
  run('board_validation',py('validate_compiled_candidate.py','--compile-job',job,'--compiler-pid',0,'--export',parent/'export','--transform-report',job/'export/verification.json','--data',data,'--board-root','/tmp','--candidate',out/'candidate','--validation',out/'garage_board','--output',out/'board_controller'),required=[out/'candidate/candidate_profile.json',out/'garage_board/comparison.json',out/'board_controller/controller.json'])
  for name in ['vehicle','public']:
   view=out/(name+'_validation_view')
   if not view.exists():
    view.mkdir();(view/'images').symlink_to(data/'images');(view/'instances_val.json').write_bytes((data/('instances_'+name+'_val.json')).read_bytes());write(view/'manifest.json',dict(training_eligible=False,evaluation_only=True,source_manifest_sha256=sha(data/'manifest.json')))
   run(name+'_protocol',py('evaluate_detector_protocol.py','--profile',out/'candidate/candidate_profile.json','--data',view,'--split','val','--output',out/(name+'_protocol')),required=[out/(name+'_protocol')/'comparison.json',out/(name+'_protocol')/'coco.json'])
  run('garage_protocol',py('evaluate_detector_protocol.py','--profile',out/'candidate/candidate_profile.json','--data',data,'--split','val','--output',out/'garage_protocol'),required=[out/'garage_protocol/comparison.json',out/'garage_protocol/coco.json'])
  save('completed_private_hbm_and_protocol_validation')
 except Exception as e:
  state['error']=repr(e);save('failed');raise
if __name__=='__main__':main()
