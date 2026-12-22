#!/usr/bin/env python3
"""Isolated garage-domain FCOS training; no production model activation.

Data: instances_train.json (garage plus replay), instances_val.json (garage),
instances_vehicle_val.json (previous 104 frames), instances_public_val.json
(previous 166 frames). COCO category IDs are 1..6, supervision IDs are 0..5.
"""
import argparse
import collections
import copy
import hashlib
import json
import logging
import math
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

from native_float import build_model, checkpoint_with_metadata, supervised_loss, training_losses
from train_native import CLASSES, ROOT, collate, device_batch, save_checkpoint
from train_resolution import ResolutionSamples, evaluate

DOMAIN = 'garage_20261114'
SPLITS = {'garage': 'val', 'vehicle': 'vehicle_val', 'public': 'public_val'}
SEED = 20261114
POLICY = {
    'version': 2,
    'revision_reason': 'Frozen before any epoch result after initial proposal-derived validation reached an AP50 ceiling; use independently redrawn validation boxes and preserve the original run/policy.',
    'primary': 'garage stone COCO AP50:95 improves; ties require improvement of F1 at fixed score0.58',
    'maximum_garage_stone_ap50_drop': 0.01,
    'maximum_vehicle_five_class_mean_drop': 0.03,
    'maximum_public_person_ap50_drop': 0.03,
    'fixed_stone_score_threshold': 0.58,
    'ranking': ['garage_stone_ap50_95', 'garage_stone_fixed_f1', 'negative_garage_stone_fixed_fp', 'garage_stone_fixed_tp'],
    'strict_improvement': 'AP50:95 must strictly improve or tie while fixed-threshold F1 strictly improves; FP/TP alone cannot qualify an unchanged F1.',
    'absent_ground_truth': 'None is excluded from means, never converted to zero',
    'promotion': 'float candidate only; no production profile or BPU activation',
}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(path, data):
    path = Path(path)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def rng_state():
    return dict(python=random.getstate(), numpy=np.random.get_state(),
                torch=torch.get_rng_state(), cuda=torch.cuda.get_rng_state_all())


def restore_rng(state):
    random.setstate(state['python'])
    np.random.set_state(state['numpy'])
    torch.set_rng_state(state['torch'].cpu())
    torch.cuda.set_rng_state_all([value.cpu() for value in state['cuda']])


class Draws(Dataset):
    """Per-draw augmentation seed makes worker scheduling/resume irrelevant."""
    def __init__(self, samples, indices, epoch, offset=0):
        self.samples, self.indices, self.epoch, self.offset = samples, indices, epoch, offset

    def __len__(self):
        return len(self.indices) - self.offset

    def __getitem__(self, index):
        draw = index + self.offset
        previous = random.getstate()
        try:
            random.seed('%s:%s:%s' % (SEED, self.epoch, draw))
            return self.samples[int(self.indices[draw])]
        finally:
            random.setstate(previous)


def sampling_weights(samples, fraction):
    presence = [set(int(box[4]) for box in samples.boxes[row['id']]) for row in samples.rows]
    local = [row.get('source_domain') == DOMAIN for row in samples.rows]
    weights = np.zeros(len(samples), dtype=np.float64)
    for domain, mass in [(True, fraction), (False, 1 - fraction)]:
        priorities = [1., 1., 1., 3., 1., 0.] if domain else [3., 3., 1., 1., 1., 2.]
        indices = [i for i, value in enumerate(local) if value == domain]
        counts = collections.Counter(c for i in indices for c in presence[i])
        negatives = sum(not presence[i] for i in indices)
        for i in indices:
            weights[i] = (sum(priorities[c] / counts[c] for c in presence[i])
                          if presence[i] else .5 / max(1, negatives))
        total = sum(weights[i] for i in indices)
        if not indices or total <= 0:
            raise ValueError('Both garage and original replay training images are required')
        weights[indices] *= mass / total
    return weights


def fixed_stone_operating_point(doc, predictions, threshold=0.58):
    """Count actual COCO IoU=.5 matches above a fixed, untuned score cutoff.

    Uses the existing float decoder's candidate/NMS settings. This reports the
    production score cutoff, not a BPU/ground-filter/production-protocol score.
    """
    import contextlib
    import io
    from pycocotools.coco import COCO
    from pycocotools.cocoeval import COCOeval
    if len(doc['images']) != len(predictions):
        raise ValueError('Fixed-point image/prediction count differs')
    category = next(c for c in doc['categories'] if c['name'] == 'stone')
    category_id = category['id']
    known = [(im, values) for im, values in zip(doc['images'], predictions)
             if category_id - 1 in im['supervised_classes']]
    ids = {im['id'] for im, _ in known}
    total = sum(a['category_id'] == category_id and a['image_id'] in ids and not a.get('iscrowd', 0)
                for a in doc['annotations'])
    result = dict(threshold=threshold, iou=0.5, objects=total, images=len(ids), max_detections=100,
                  scope='Saved float decoder predictions at fixed production score cutoff; no runtime ground filter, second NMS, BPU or live metric claim')
    if not total:
        return dict(result, tp=None, fp=None, fn=None, precision=None, recall=None, f1=None)
    boxes = []
    for im, values in known:
        for value in values:
            if value['class_id'] != category_id - 1:
                continue
            x, y, right, bottom = value['bbox_original']
            boxes.append(dict(image_id=im['id'], category_id=category_id,
                              bbox=[x, y, right-x, bottom-y], score=value['confidence']))
    with contextlib.redirect_stdout(io.StringIO()):
        gt = COCO(); gt.dataset = copy.deepcopy(doc); gt.dataset.setdefault('info', {}); gt.createIndex()
        if boxes:
            dt = gt.loadRes(boxes)
        else:
            dt = COCO(); dt.dataset = dict(images=doc['images'], categories=doc['categories'], annotations=[]); dt.createIndex()
        evaluation = COCOeval(gt, dt, 'bbox')
        evaluation.params.imgIds = sorted(ids); evaluation.params.catIds = [category_id]
        evaluation.evaluate()
        tp = fp = 0
        for im in evaluation.evalImgs:
            if im is None or im['aRng'] != evaluation.params.areaRng[0]:
                continue
            for score, match, ignore in zip(im['dtScores'], im['dtMatches'][0], im['dtIgnore'][0]):
                if not ignore and score >= threshold:
                    tp += bool(match); fp += not bool(match)
    precision, recall = tp / max(1, tp + fp), tp / total
    return dict(result, tp=tp, fp=fp, fn=total-tp, precision=precision, recall=recall,
                f1=2*precision*recall/max(1e-12, precision+recall))


def report_scores(reports):
    old = [reports['vehicle']['ap50'][c] for c in CLASSES[:5]]
    known = [value for value in old if value is not None]
    fixed = reports['garage']['fixed_stone_operating']
    return dict(garage_stone_ap50=reports['garage']['ap50']['stone'],
                garage_stone_ap50_95=reports['garage']['ap50_95']['stone'],
                garage_stone_fixed_f1=fixed['f1'], garage_stone_fixed_precision=fixed['precision'],
                garage_stone_fixed_recall=fixed['recall'], garage_stone_fixed_tp=fixed['tp'],
                garage_stone_fixed_fp=fixed['fp'], garage_stone_fixed_threshold=fixed['threshold'],
                vehicle_five_class_mean_ap50=float(np.mean(known)) if known else None,
                vehicle_measured_classes=[c for c in CLASSES[:5] if reports['vehicle']['ap50'][c] is not None],
                public_person_ap50=reports['public']['ap50']['person'])


def selection(reports, initial):
    current, base = report_scores(reports), report_scores(initial)
    keys = ['garage_stone_ap50', 'vehicle_five_class_mean_ap50', 'public_person_ap50',
            'garage_stone_ap50_95', 'garage_stone_fixed_f1', 'garage_stone_fixed_tp', 'garage_stone_fixed_fp']
    known = all(current[k] is not None and base[k] is not None for k in keys)
    same_classes = current['vehicle_measured_classes'] == base['vehicle_measured_classes']
    retained = (known and same_classes and
                current[keys[0]] >= base[keys[0]] - POLICY['maximum_garage_stone_ap50_drop'] and
                current[keys[1]] >= base[keys[1]] - POLICY['maximum_vehicle_five_class_mean_drop'] and
                current[keys[2]] >= base[keys[2]] - POLICY['maximum_public_person_ap50_drop'])
    ap_improved = known and current['garage_stone_ap50_95'] > base['garage_stone_ap50_95'] + 1e-12
    ap_tied = known and abs(current['garage_stone_ap50_95'] - base['garage_stone_ap50_95']) <= 1e-12
    f1_improved = known and current['garage_stone_fixed_f1'] > base['garage_stone_fixed_f1'] + 1e-12
    improved = ap_improved or (ap_tied and f1_improved)
    return dict(scores=current, retained=bool(retained), improved=bool(improved),
                ap50_95_improved=bool(ap_improved), fixed_f1_improved=bool(f1_improved),
                eligible=bool(retained and improved),
                ranking=[current['garage_stone_ap50_95'], current['garage_stone_fixed_f1'],
                         -current['garage_stone_fixed_fp'], current['garage_stone_fixed_tp']] if known else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--init-checkpoint', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=12)
    parser.add_argument('--epoch-samples', type=int, default=1200)
    parser.add_argument('--lr', type=float, default=3e-5)
    parser.add_argument('--garage-fraction', type=float, default=.55)
    parser.add_argument('--batch-size', type=int, default=2)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--resume', nargs='?', const='last', help='Resume last.pt or specified checkpoint')
    parser.add_argument('--smoke-steps', type=int, default=0)
    args = parser.parse_args()
    if not 0 < args.garage_fraction < 1 or min(args.epochs, args.epoch_samples, args.batch_size, args.lr) <= 0:
        raise ValueError('Positive recipe parameters and a mixed-domain fraction are required')
    if args.workers < 0 or args.smoke_steps < 0 or (args.resume and args.smoke_steps):
        raise ValueError('Invalid workers/smoke or smoke resume request')
    data, out = args.data.resolve(), args.output.resolve()
    data_paths = [data / 'manifest.json', data / 'instances_train.json'] + [data / ('instances_' + s + '.json') for s in SPLITS.values()]
    manifest = json.loads(data_paths[0].read_bytes())
    if not manifest.get('training_eligible') or (data / 'REVOCATION.json').exists():
        raise ValueError('Explicitly eligible reviewed garage training data required')
    data_hashes = {p.name: sha(p) for p in data_paths}
    source_paths = [Path(__file__), Path(__file__).with_name('native_float.py'),
                    Path(__file__).with_name('train_native.py'), Path(__file__).with_name('train_resolution.py'),
                    Path(__file__).with_name('audit_operating_points.py'),
                    ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py']
    source_hashes = {str(p.resolve().relative_to(ROOT)): sha(p) for p in source_paths}
    recipe = dict(epochs=args.epochs, epoch_samples=args.epoch_samples, lr=args.lr,
                  garage_fraction=args.garage_fraction, batch_size=args.batch_size, input_size=1280,
                  architecture='official', seed=SEED, init_checkpoint_sha256=sha(args.init_checkpoint))
    if args.resume:
        old = json.loads((out / 'run.json').read_bytes())
        if old['recipe'] != recipe or old['data_hashes'] != data_hashes or old['source_hashes'] != source_hashes:
            raise ValueError('Resume requires identical recipe, source and annotations')
        if json.loads((out / 'selection_policy.json').read_bytes()) != POLICY:
            raise ValueError('Frozen selection policy changed')
    else:
        out.mkdir(parents=True, exist_ok=False)
        write(out / 'selection_policy.json', POLICY)
        for source in source_paths:
            target = out / 'source' / source.resolve().relative_to(ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(source.read_bytes())
    logging.getLogger().setLevel(logging.WARNING)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    random.seed(SEED); np.random.seed(SEED); torch.manual_seed(SEED)
    state, initialization = checkpoint_with_metadata(args.init_checkpoint)
    if initialization['architecture'] != 'official':
        raise ValueError('Expected the production official six-class FCOS architecture')
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main')
    model.load_state_dict(state, strict=True)
    model.cuda()
    train = ResolutionSamples(data, 'train', 1280, augment=True)
    evaluations = {name: ResolutionSamples(data, split, 1280) for name, split in SPLITS.items()}
    # Cache keys in the established loader use image stems, so reject ambiguous names.
    stems = {}
    for samples in [train, *evaluations.values()]:
        for row in samples.rows:
            stem = Path(row['file_name']).stem
            if stem in stems and stems[stem] != row['file_name']:
                raise ValueError('Dataset needs unique image stems: ' + stem)
            stems[stem] = row['file_name']
            if not row.get('supervised_classes') or not set(row['supervised_classes']) <= set(range(6)):
                raise ValueError('Every training/evaluation image needs explicit known classes')
    weights = sampling_weights(train, args.garage_fraction)
    write(out / 'sampling.json', dict(garage_fraction=float(sum(w for w, r in zip(weights, train.rows) if r.get('source_domain') == DOMAIN)),
                                     garage_images=sum(r.get('source_domain') == DOMAIN for r in train.rows),
                                     replay_images=sum(r.get('source_domain') != DOMAIN for r in train.rows),
                                     weights_sha256=hashlib.sha256(weights.tobytes()).hexdigest()))
    modules = training_losses(tuple(model.head.out_strides))
    optimizer = torch.optim.AdamW([dict(params=model.backbone.parameters(), lr=args.lr * .2),
                                  dict(params=model.neck.parameters(), lr=args.lr * .5),
                                  dict(params=model.head.parameters(), lr=args.lr)], weight_decay=.0001)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=args.lr * .01)
    started = time.monotonic()
    elapsed_before = 0.
    run = dict(status='initializing', recipe=recipe, data_hashes=data_hashes, source_hashes=source_hashes,
               args={k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
               classes=CLASSES, initialization=initialization, architecture='official', input_size=1280,
               environment=dict(torch=torch.__version__, numpy=np.__version__, opencv=cv2.__version__,
                                cuda=torch.version.cuda, gpu=torch.cuda.get_device_name(), tf32=False),
               label_provenance=manifest.get('label_provenance', manifest.get('annotation_method', manifest.get('annotation_origin'))),
               scope='Garage float adaptation; partial supervision, original replay and three distinct validation sets. No test use, production activation or vehicle operations.',
               resume_semantics='Checkpoint after optimizer update; per-epoch fixed draws/per-draw Python augmentation seed, all optimizer/scheduler/RNG states restored.')
    progress = dict(epoch=1, next_batch=0, steps=0, completed_epochs=0, best_epoch=None,
                    best_ranking=None, totals={}, sample_counts={}, baseline=None, records=[])
    stop_requested = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda number, frame: stop_requested.append(number))

    def save_run(status=None):
        if status:
            run['status'] = status
        run.update(elapsed_s=elapsed_before + time.monotonic() - started,
                   steps=progress['steps'], completed_epochs=progress['completed_epochs'],
                   best_epoch=progress['best_epoch'], current_epoch=progress['epoch'],
                   next_batch=progress['next_batch'])
        write(out / 'run.json', run)

    def check_data():
        if {p.name: sha(p) for p in data_paths} != data_hashes:
            raise ValueError('Frozen annotation or manifest changed during training')

    def evaluate_all(prefix):
        reports = {}
        for name, samples in evaluations.items():
            _, predictions = evaluate(model, samples, args.workers)
            prediction_path = out / (prefix + '_' + name + '_predictions.json')
            report_path = out / (prefix + '_' + name + '_coco.json')
            write(prediction_path, predictions)
            with report_path.with_suffix('.log').open('w') as log:
                subprocess.run([sys.executable, str(ROOT / 'tools/fcos_selftest/audit_operating_points.py'),
                                '--annotations', str(data / ('instances_' + SPLITS[name] + '.json')),
                                '--predictions', str(prediction_path), '--output', str(report_path)],
                               stdout=log, stderr=subprocess.STDOUT, check=True)
            actual = json.loads(report_path.read_bytes())
            reports[name] = dict(ap50={k: v['coco_ap50'] for k, v in actual['per_class'].items()},
                                 ap50_95={k: v['coco_ap50_95'] for k, v in actual['per_class'].items()},
                                 report=str(report_path), report_sha256=sha(report_path))
            if name == 'garage':
                annotation = json.loads((data / ('instances_' + SPLITS[name] + '.json')).read_bytes())
                fixed = fixed_stone_operating_point(annotation, predictions, POLICY['fixed_stone_score_threshold'])
                fixed_path = out / (prefix + '_garage_fixed058.json')
                write(fixed_path, fixed)
                reports[name].update(fixed_stone_operating=fixed, fixed_stone_report=str(fixed_path),
                                     fixed_stone_report_sha256=sha(fixed_path))
        check_data()
        return reports

    def checkpoint(path):
        save_run()
        save_checkpoint(path, state_dict=model.state_dict(), optimizer=optimizer.state_dict(),
                        scheduler=scheduler.state_dict(), rng=rng_state(), progress=copy.deepcopy(progress),
                        epoch=progress['completed_epochs'], classes=CLASSES, run=copy.deepcopy(run),
                        validation=progress['records'][-1]['validation'] if progress['records'] else progress['baseline'])

    if args.resume:
        resume_path = out / 'last.pt' if args.resume == 'last' else Path(args.resume).resolve()
        saved = torch.load(resume_path, map_location='cpu')
        # A power loss can occur after immutable epoch_NN.pt was atomically
        # saved but before last.pt was replaced. Recover the completed epoch.
        if args.resume == 'last':
            completed = sorted(out.glob('epoch_[0-9][0-9].pt'))
            if completed and int(completed[-1].stem.split('_')[-1]) > saved['progress']['completed_epochs']:
                newer = torch.load(completed[-1], map_location='cpu')
                if newer['progress']['steps'] >= saved['progress']['steps']:
                    resume_path, saved = completed[-1], newer
        if saved['run']['recipe'] != recipe or saved['run']['data_hashes'] != data_hashes or saved['run']['source_hashes'] != source_hashes:
            raise ValueError('Resume checkpoint belongs to another recipe/data/source')
        model.load_state_dict(saved['state_dict'], strict=True)
        optimizer.load_state_dict(saved['optimizer']); scheduler.load_state_dict(saved['scheduler'])
        progress = saved['progress']; elapsed_before = saved['run']['elapsed_s']
        restore_rng(saved['rng'])
        run['resume'] = dict(path=str(resume_path), sha256=sha(resume_path), epoch=progress['epoch'], next_batch=progress['next_batch'])
        if progress['best_epoch'] is not None and not (out / 'best.pt').exists():
            import shutil
            shutil.copy2(out / ('epoch_%02d.pt' % progress['best_epoch']), out / 'best.pt')
    save_run()
    try:
        if not args.smoke_steps and progress['baseline'] is None:
            save_run('baseline_evaluation')
            progress['baseline'] = evaluate_all('baseline')
            write(out / 'baseline.json', progress['baseline'])
            checkpoint(out / 'initial.pt'); checkpoint(out / 'last.pt')
            print(json.dumps(dict(stage='baseline',scores=report_scores(progress['baseline']))), flush=True)
        if args.smoke_steps:
            # One real garage frame and one replay representative for each class.
            indices = [next(i for i, row in enumerate(train.rows) if row.get('source_domain') == DOMAIN)]
            for category in range(6):
                indices.append(next(i for i, row in enumerate(train.rows)
                                    if row.get('source_domain') != DOMAIN and
                                    any(int(b[4]) == category for b in train.boxes[row['id']])))
            indices = (indices * math.ceil(args.smoke_steps * args.batch_size / len(indices)))[:args.smoke_steps * args.batch_size]
        smoke_records = []
        while progress['epoch'] <= args.epochs:
            epoch = progress['epoch']
            if not args.smoke_steps:
                generator = torch.Generator().manual_seed(SEED + epoch)
                indices = torch.multinomial(torch.as_tensor(weights), args.epoch_samples, replacement=True, generator=generator).tolist()
            offset = progress['next_batch'] * args.batch_size
            loader = DataLoader(Draws(train, indices, epoch, min(offset, len(indices))),
                                batch_size=args.batch_size, shuffle=False, num_workers=args.workers,
                                collate_fn=collate, pin_memory=True,
                                generator=torch.Generator().manual_seed(SEED * 2 + epoch))
            model.train()
            for module in model.modules():
                if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
                    module.eval()
            save_run('training')
            totals = collections.Counter(progress['totals'])
            sample_counts = collections.Counter(progress['sample_counts'])
            for batch in loader:
                for row in batch['rows']:
                    sample_counts['garage' if train.rows[row['index']].get('source_domain') == DOMAIN else 'replay'] += 1
                gpu, supervision = device_batch(batch)
                optimizer.zero_grad(set_to_none=True)
                outputs = model({'img': gpu['img']})
                if args.smoke_steps:
                    for logits in outputs[0]:
                        logits.retain_grad()
                    targets = modules[0](gpu, outputs)[0]
                losses = supervised_loss(outputs, gpu, supervision, modules, exclusive_positives=True)
                loss = sum(losses.values())
                if not torch.isfinite(loss):
                    raise ValueError('Nonfinite garage training loss')
                loss.backward()
                if args.smoke_steps:
                    positive = (targets['target'] >= 0) & (targets['target'] < 6) & (targets['weight'] > 0)
                    grad = torch.cat([v.grad.permute(0, 2, 3, 1).reshape(len(batch['rows']), -1, 6) for v in outputs[0]], dim=1)
                    unknown = (supervision[:, None, :] == 0).expand_as(grad).reshape(-1, 6) & (~positive[:, None])
                    masked = grad.reshape(-1, 6)[unknown]
                    error = float(masked.abs().max()) if masked.numel() else 0.
                    if error != 0:
                        raise ValueError('Unannotated background class received training gradient')
                    gradients = [p.grad for p in model.parameters() if p.grad is not None]
                    if not gradients or not all(torch.isfinite(g).all() for g in gradients):
                        raise ValueError('Missing or nonfinite gradients')
                    smoke_records.append(dict(images=[train.rows[row['index']]['file_name'] for row in batch['rows']],
                                              labels=[v.tolist() for v in batch['gt_classes']],
                                              supervision=batch['supervision'].tolist(),
                                              unknown_background_max_gradient=error,
                                              unknown_gradient_elements=masked.numel(), finite_gradient_tensors=len(gradients)))
                norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 10.)
                if not torch.isfinite(norm):
                    raise ValueError('Nonfinite gradient norm')
                optimizer.step()
                progress['steps'] += 1; progress['next_batch'] += 1
                for key, value in losses.items():
                    totals[key] += float(value.detach())
                progress.update(totals=dict(totals), sample_counts=dict(sample_counts))
                if progress['next_batch'] % 25 == 0 or args.smoke_steps:
                    print(json.dumps(dict(epoch=epoch, batch=progress['next_batch'], steps=progress['steps'],
                                          loss=float(loss.detach()), gradient_norm=float(norm), sample_counts=dict(sample_counts))), flush=True)
                    save_run()
                if not args.smoke_steps and (progress['next_batch'] % 50 == 0 or stop_requested):
                    checkpoint(out / 'last.pt')
                if stop_requested:
                    save_run('interrupted_checkpoint_saved')
                    raise SystemExit(128 + stop_requested[0])
                if args.smoke_steps and progress['steps'] >= args.smoke_steps:
                    run['smoke_records'] = smoke_records
                    run['actual_unknown_mask_elements_checked'] = sum(r['unknown_gradient_elements'] for r in smoke_records)
                    if not run['actual_unknown_mask_elements_checked']:
                        raise ValueError('Smoke did not exercise partial-label masks')
                    save_run('smoke_passed')
                    return
            if not args.smoke_steps:
                # Snapshot before evaluation makes interruption during COCO scoring recoverable.
                checkpoint(out / 'last.pt')
            save_run('epoch_evaluation')
            reports = evaluate_all('epoch_%02d' % epoch)
            decision = selection(reports, progress['baseline'])
            record = dict(epoch=epoch, loss={k: v / max(1, progress['next_batch']) for k, v in totals.items()},
                          validation=reports, selection=decision, sample_counts=dict(sample_counts))
            progress['records'].append(record)
            improved = decision['eligible'] and (progress['best_ranking'] is None or decision['ranking'] > progress['best_ranking'])
            if improved:
                progress.update(best_epoch=epoch, best_ranking=decision['ranking'])
            scheduler.step()
            progress.update(completed_epochs=epoch, epoch=epoch + 1, next_batch=0, totals={}, sample_counts={})
            path = out / ('epoch_%02d.pt' % epoch)
            if path.exists():
                raise ValueError('Immutable epoch checkpoint already exists: ' + str(path))
            checkpoint(path)
            if improved:
                checkpoint(out / 'best.pt')
            checkpoint(out / 'last.pt')
            write(out / 'epochs.json', progress['records'])
            write(out / 'selection.json', dict(policy=POLICY, initialization=report_scores(progress['baseline']),
                                              selected_epoch=progress['best_epoch'], selected_ranking=progress['best_ranking'],
                                              candidates=[dict(epoch=r['epoch'], **r['selection']) for r in progress['records']],
                                              production_activated=False))
            print(json.dumps(dict(epoch=epoch, decision=decision, best_epoch=progress['best_epoch'])), flush=True)
            if stop_requested:
                save_run('interrupted_checkpoint_saved')
                raise SystemExit(128 + stop_requested[0])
        save_run('float_training_complete')
    except Exception as error:
        run['error'] = repr(error)
        save_run('failed')
        raise


if __name__ == '__main__':
    main()
