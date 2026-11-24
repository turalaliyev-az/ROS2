"""Collect a run's results into the report folder: cropped map, map.json, data, screenshots."""
import json
import os
import shutil
import sys
import time

import numpy as np
from PIL import Image
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RUN, SITE = sys.argv[1], sys.argv[2]

summary = json.load(open(os.path.join(RUN, 'summary.json')))
frames = json.load(open(os.path.join(RUN, 'frames.json')))
meta = yaml.safe_load(open(os.path.join(HERE, 'home', 'maps', 'Texnopark.yaml')))
grid = np.array(Image.open(os.path.join(HERE, 'world', 'Texnopark_world.pgm')))
res, (ox, oy) = meta['resolution'], meta['origin'][:2]
h = grid.shape[0]

# the area the run used, with room around it
xs = [f['x'] for f in frames] + [t['x'] for t in summary['tables'].values()] + [summary['home']['x']]
ys = [f['y'] for f in frames] + [t['y'] for t in summary['tables'].values()] + [summary['home']['y']]
x0, x1, y0, y1 = min(xs) - 3, max(xs) + 3, min(ys) - 3, max(ys) + 3
side = max(x1 - x0, y1 - y0)                       # square, for the square canvas
cxm, cym = (x0 + x1) / 2, (y0 + y1) / 2
x0, x1, y0, y1 = cxm - side / 2, cxm + side / 2, cym - side / 2, cym + side / 2
c0, c1 = int((x0 - ox) / res), int((x1 - ox) / res)
r0, r1 = h - int((y1 - oy) / res), h - int((y0 - oy) / res)
crop = np.full((r1 - r0, c1 - c0), 205, dtype=np.uint8)
sr0, sr1, sc0, sc1 = max(r0, 0), min(r1, h), max(c0, 0), min(c1, grid.shape[1])
crop[sr0 - r0:sr1 - r0, sc0 - c0:sc1 - c0] = grid[sr0:sr1, sc0:sc1]
# The box is drawn by the page itself; show the robot's own map underneath.
own = np.array(Image.open(os.path.join(HERE, 'home', 'maps', 'Texnopark.pgm')))
crop[sr0 - r0:sr1 - r0, sc0 - c0:sc1 - c0] = own[sr0:sr1, sc0:sc1]

os.makedirs(os.path.join(SITE, 'shots'), exist_ok=True)
Image.fromarray(crop).save(os.path.join(SITE, 'map.png'), optimize=True)
real_x0, real_y1 = ox + c0 * res, oy + (h - r0) * res
w_m, h_m = crop.shape[1] * res, crop.shape[0] * res
json.dump({'image': 'map.png', 'ox': real_x0, 'oy': real_y1 - h_m, 'w_m': w_m, 'h_m': h_m,
           'cx': real_x0 + w_m / 2, 'cy': real_y1 - h_m / 2, 'box': summary['box'],
           'tables': summary['tables'], 'home': summary['home'],
           'date': time.strftime('%d.%m.%Y', time.localtime(os.path.getmtime(
               os.path.join(RUN, 'summary.json'))))},
          open(os.path.join(SITE, 'map.json'), 'w'))
shutil.copy(os.path.join(RUN, 'summary.json'), SITE)
with open(os.path.join(SITE, 'frames.json'), 'w') as f:
    json.dump(frames, f, separators=(',', ':'))
for name in os.listdir(os.path.join(RUN, 'shots')):
    shutil.copy(os.path.join(RUN, 'shots', name), os.path.join(SITE, 'shots', name))
print('map', crop.shape, 'frames', len(frames), 'bytes',
      sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(SITE) for f in fs))
