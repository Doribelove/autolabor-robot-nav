#!/usr/bin/env python3
"""Build a scene-separated garage dataset from explicitly reviewed boxes."""
import argparse,collections,copy,hashlib,json,math,os
from pathlib import Path
from PIL import Image
ROOT=Path(__file__).resolve().parents[2]
CLASSES=['cigarette','paper','leaf','stone','bottle','person']
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,d):Path(p).write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n')
def link(a,b):
 b.parent.mkdir(parents=True,exist_ok=True)
 if b.exists():
  if sha(a)!=sha(b):raise ValueError('Image name collision: '+str(b))
  return
 os.link(a,b)
def main():
 p=argparse.ArgumentParser();p.add_argument('--base',type=Path,default=ROOT/'runtime/fcos_goal_20261108/data_v22_vehicle_targets');p.add_argument('--labels',type=Path,nargs='+',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 base=a.base.resolve();out=a.output.resolve();old=read(base/'instances_train.json');old_manifest=read(base/'manifest.json')
 if not old_manifest['training_eligible']:raise ValueError('Base training corpus is not eligible')
 records=[];groups=collections.defaultdict(set);seen=set();annotations_by_split={s:dict(images=[],annotations=[],categories=old['categories']) for s in ['train','val','test']}
 # Validate completely before writing a dataset.
 for label in a.labels:
  for row in read(label):
   path=Path(row['file']).resolve();category=int(row['class_id']);split=row.get('split','train');boxes=row['boxes'];group=row['group']
   if split not in annotations_by_split or category not in range(5):raise ValueError('Unknown split/class')
   with Image.open(path) as im:
    w,h=im.size
    if im.getexif().get(274,1) not in [0,1]:raise ValueError('Orientation must be explicitly normalized')
    im.verify()
   digest=sha(path)
   if digest in seen:raise ValueError('Duplicate imported image')
   seen.add(digest);groups[group].add(split)
   for b in boxes:
    if len(b)!=4 or not all(math.isfinite(v) for v in b) or not(0<=b[0]<b[2]<=w and 0<=b[1]<b[3]<=h):raise ValueError('Invalid reviewed box '+str(path))
   if not boxes:raise ValueError('This importer expects reviewed positive examples')
   records.append(dict(row,split=split,width=w,height=h,sha256=digest,file=str(path)))
 if any(len(v)>1 for v in groups.values()):raise ValueError('Capture group crosses partitions')
 if not all(any(r['split']==s for r in records) for s in ['train','val','test']):raise ValueError('Expected train, validation, reserved test')
 out.mkdir(parents=True,exist_ok=False)
 for row in records:
  s=row['split'];doc=annotations_by_split[s];ident=len(doc['images'])+1;name='images/garage_'+row['sha256'][:24]+'.jpg'
  link(Path(row['file']),out/name)
  doc['images'].append(dict(id=ident,file_name=name,width=row['width'],height=row['height'],sha256=row['sha256'],source='garage_20261114_'+CLASSES[row['class_id']],source_domain='garage_20261114',group=row['group'],supervised_classes=[row['class_id']],annotation_origin='AI visual review and correction; no user-supplied labels'))
  for x,y,x2,y2 in row['boxes']:
   doc['annotations'].append(dict(id=len(doc['annotations'])+1,image_id=ident,category_id=row['class_id']+1,bbox=[x,y,x2-x,y2-y],area=(x2-x)*(y2-y),iscrowd=0))
 for s,doc in annotations_by_split.items():write(out/('instances_garage_'+s+'.json'),doc)
 # Old train and validation roles remain unchanged; original tests are untouched.
 merged=copy.deepcopy(old);io=max(v['id']for v in old['images']);ao=max(v['id']for v in old['annotations'])
 for im in old['images']:link(base/im['file_name'],out/im['file_name'])
 for im in annotations_by_split['train']['images']:merged['images'].append(dict(im,id=im['id']+io))
 for an in annotations_by_split['train']['annotations']:merged['annotations'].append(dict(an,id=an['id']+ao,image_id=an['image_id']+io))
 write(out/'instances_train.json',merged)
 write(out/'instances_val.json',annotations_by_split['val'])
 preserved={}
 for oldname,newname in [('instances_vehicle_val.json','instances_vehicle_val.json'),('instances_val.json','instances_public_val.json')]:
  doc=read(base/oldname)
  for im in doc['images']:link(base/im['file_name'],out/im['file_name'])
  (out/newname).write_bytes((base/oldname).read_bytes());preserved[newname]=sha(out/newname)
 # Detect byte identity leakage across *all* train/validation/test roles.
 split_hashes={}
 for split,name in [('train','instances_train.json'),('garage_val','instances_val.json'),('vehicle_val','instances_vehicle_val.json'),('public_val','instances_public_val.json'),('garage_test','instances_garage_test.json')]:
  split_hashes[split]={sha(out/im['file_name']) for im in read(out/name)['images']}
 for s,h in split_hashes.items():
  for t,j in split_hashes.items():
   if s<t and h&j:raise ValueError('Cross-split duplicate '+s+' '+t)
 manifest=dict(training_eligible=True,created='2026-11-14',annotation_origin='AI visual review/correction of model-assisted stone proposals and direct small-class boxes; not human ground truth',domain='garage_20261114',base=str(base),base_manifest_sha256=sha(base/'manifest.json'),train_annotations_sha256=sha(out/'instances_train.json'),preserved_split_sha256=preserved,reviewed_label_files={str(f.resolve()):sha(f) for f in a.labels},counts={s:dict(images=len(v['images']),boxes=len(v['annotations']))for s,v in annotations_by_split.items()},total_train_images=len(merged['images']),groups={k:list(v)for k,v in groups.items()},test_used_for_selection=False,scope='Same garage and known physical objects, held-out capture bursts; not unseen site or new object generalization. Small-class photos are training only; validation uses a separate stone burst and previous vehicle/public data. Original test sets remain untouched.')
 write(out/'import_inventory.json',records);write(out/'manifest.json',manifest);print(json.dumps(manifest,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
