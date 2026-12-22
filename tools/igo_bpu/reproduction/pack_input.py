#!/usr/bin/env python3
"""Pack using freshly queried model metadata, never a hard-coded stride."""
import argparse
import json
from pathlib import Path
import numpy as np

ap=argparse.ArgumentParser()
ap.add_argument('--root',type=Path,required=True)
a=ap.parse_args()
spec=json.loads((a.root/'round_00/summary.json').read_text())['metadata']['inputs'][0]
x=np.load(a.root/'input.npy')
assert spec['type']==7 and list(x.shape)==spec['shape']
buffer=np.zeros(spec['bytes'],dtype=np.uint8)
view=np.ndarray(spec['shape'],dtype=np.float32,buffer=buffer,strides=spec['strides'])
view[...] = x
buffer.tofile(a.root/'input_aligned.bin')
