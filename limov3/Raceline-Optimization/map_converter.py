#!/usr/bin/env python
# coding: utf-8

# # Map Converter
# This is a Jupyter Notebook to Convert a `.png` or `.pgm` + `.yaml` of a map into a `.csv` that can be fed into the TUMFTM functions.
# 
# High Level Steps:
# 1. Get the Euclidean Distance Transform of the map
# 2. Apply skeletonization to the map to extract centerlines
# 3. Run DFS to extract the centerline xy coordinates in order
# 4. Apply the transformations to go from pixel to meter coordinate frame
# 
# 
# Map Conditions:
# - Map edges should be well defined, inside should be white, walls are black and outside is grey

# In[169]:


import numpy as np
from skimage.morphology import skeletonize
import matplotlib.pyplot as plt
import yaml
import scipy
from scipy.ndimage import distance_transform_edt as edt
from PIL import Image
import os
import sys

# In[170]:

MAP_NAME = sys.argv[1] if len(sys.argv) > 1 else "limo_ackermann_map"
print(f"MAP_NAME = {MAP_NAME}")

TRACK_WIDTH_MARGIN = 0.0 # Extra Safety margin, in meters


# In[171]:


# Modified from https://github.com/CL2-UWaterloo/Head-to-Head-Autonomous-Racing/blob/main/gym/f110_gym/envs/laser_models.py
# load map image

if os.path.exists(f"maps/{MAP_NAME}.png"):
    map_img_path = f"maps/{MAP_NAME}.png"
elif os.path.exists(f"maps/{MAP_NAME}.pgm"):
    map_img_path = f"maps/{MAP_NAME}.pgm"
else:
    raise Exception("Map not found!")

map_yaml_path = f"maps/{MAP_NAME}.yaml"
raw_map_img = np.array(Image.open(map_img_path).transpose(Image.FLIP_TOP_BOTTOM))
raw_map_img = raw_map_img.astype(np.float64)

plt.figure(figsize=(10, 10))
plt.imshow(raw_map_img, cmap='gray', origin='lower')


# In[172]:


# grayscale -> binary. Converts grey to black
map_img = raw_map_img.copy()
map_img[map_img <= 210.] = 0
map_img[map_img > 210.] = 1

map_height = map_img.shape[0]
# map_width = map_img.shape[1]
map_img
plt.figure(figsize=(10, 10))
plt.imshow(map_img, cmap='gray', origin='lower')


# In[173]:


plt.figure(figsize=(10, 10))
# Calculate Euclidean Distance Transform (tells us distance to nearest wall)
dist_transform = scipy.ndimage.distance_transform_edt(map_img)
plt.imshow(dist_transform, cmap='gray', origin='lower')


# In[174]:


# Threshold the distance transform to create a binary image
THRESHOLD = 0.25 # You should play around with this number. Is you say hairy lines generated, either clean the map so it is more curvy or increase this number
centers = dist_transform > THRESHOLD*dist_transform.max()
plt.figure(figsize=(10, 10))
plt.imshow(centers, origin='lower', cmap='gray')


# In[175]:


plt.figure(figsize=(10, 10))
centerline = skeletonize(centers)
plt.imshow(centerline, origin='lower', cmap='gray')

# Diagnose skeleton connectivity
ys, xs = np.where(centerline)

endpoints = []
branchpoints = []

for x, y in zip(xs, ys):
    n = 0

    for dx in [-1, 0, 1]:
        for dy in [-1, 0, 1]:
            if dx == 0 and dy == 0:
                continue

            nx = x + dx
            ny = y + dy

            if (0 <= nx < centerline.shape[1] and
                0 <= ny < centerline.shape[0] and
                centerline[ny, nx]):
                n += 1

    if n == 1:
        endpoints.append((x, y))
    elif n > 2:
        branchpoints.append((x, y))

print("skeleton pixels =", len(xs))
print("endpoints =", len(endpoints))
print("branchpoints =", len(branchpoints))
print("endpoint coordinates =", endpoints)


# In[ ]:


# Analyze skeleton graph
import networkx as nx

G = nx.Graph()

ys, xs = np.where(centerline)

for x, y in zip(xs, ys):
    G.add_node((x, y))

for x, y in zip(xs, ys):
    for dx in [-1, 0, 1]:
        for dy in [-1, 0, 1]:

            if dx == 0 and dy == 0:
                continue

            q = (x + dx, y + dy)

            if q in G:
                G.add_edge((x, y), q)

cycles = nx.cycle_basis(G)

print("connected components =", nx.number_connected_components(G))
print("number of cycles =", len(cycles))

if cycles:
    lengths = sorted([len(c) for c in cycles], reverse=True)

    print("cycle lengths =", lengths[:20])
    print("largest cycle =", lengths[0])


# In[176]:


# The centerline has the track width encoded
plt.figure(figsize=(10, 10))
centerline_dist = np.where(centerline, dist_transform, 0)
plt.imshow(centerline_dist, origin='lower', cmap='gray')


# In[177]:


LEFT_START_Y = map_height // 2 - 120


# In[178]:


NON_EDGE = 0.0
# Use DFS to extract the outer edge
left_start_y = LEFT_START_Y
left_start_x = 0
# [수정] 출력용 시작점: 이 줄에 중심선이 없으면(실제 로봇 지도처럼 크기/위치가 다른 지도) 범위를 넘어 멈추던 문제
# -> 줄 끝까지 없으면 지도 전체에서 첫 중심선 점을 사용 (결과에는 영향 없음, 중심선은 아래의 가장 큰 고리로 정함)
while left_start_x < centerline_dist.shape[1] and centerline_dist[left_start_y][left_start_x] == NON_EDGE:
	left_start_x += 1
if left_start_x >= centerline_dist.shape[1]:
	_ys, _xs = np.nonzero(centerline_dist)
	left_start_y, left_start_x = (int(_ys[0]), int(_xs[0])) if len(_ys) else (0, 0)

print(f"Starting position for left edge: {left_start_x} {left_start_y}")


# In[179]:


# Use the largest closed cycle as the centerline

largest_cycle = max(cycles, key=len)

centerline_points = []
track_widths = []

# Calculate separate left/right track widths
num_points = len(largest_cycle)

for i in range(num_points):
    x, y = largest_cycle[i]

    centerline_points.append(np.array([x, y]))

    # Tangent using points before/after the current point
    x_prev, y_prev = largest_cycle[(i - 1) % num_points]
    x_next, y_next = largest_cycle[(i + 1) % num_points]

    tx = x_next - x_prev
    ty = y_next - y_prev

    tangent_norm = np.hypot(tx, ty)

    if tangent_norm == 0:
        width = centerline_dist[y][x]
        track_widths.append(np.array([width, width]))
        continue

    tx /= tangent_norm
    ty /= tangent_norm

    # Unit normal pointing to the left
    nx = -ty
    ny = tx

    # Search nearby obstacle pixels.
    # Using nearest obstacle candidates instead of an unlimited normal ray
    # prevents unrealistically large widths around corners.
    search_radius = max(3, int(np.ceil(centerline_dist[y][x] * 2.5)))

    left_width = None
    right_width = None

    for radius in range(1, search_radius + 1):
        x0 = max(0, x - radius)
        x1 = min(map_img.shape[1] - 1, x + radius)
        y0 = max(0, y - radius)
        y1 = min(map_img.shape[0] - 1, y + radius)

        # Only inspect the outer ring at this radius
        candidates = []

        for xx in range(x0, x1 + 1):
            candidates.append((xx, y0))
            candidates.append((xx, y1))

        for yy in range(y0 + 1, y1):
            candidates.append((x0, yy))
            candidates.append((x1, yy))

        for bx, by in candidates:
            if map_img[by][bx] != 0:
                continue

            dx = bx - x
            dy = by - y

            # Signed distance along the local normal
            lateral = dx * nx + dy * ny

            # Ignore obstacle pixels mainly in front/behind the point
            longitudinal = abs(dx * tx + dy * ty)

            if abs(lateral) < 1e-6:
                continue

            # Wall candidate should be predominantly lateral
            if longitudinal > abs(lateral):
                continue

            distance = np.hypot(dx, dy)

            if lateral > 0:
                if left_width is None or distance < left_width:
                    left_width = distance
            else:
                if right_width is None or distance < right_width:
                    right_width = distance

        if left_width is not None and right_width is not None:
            break

    # Conservative fallback if one side could not be identified
    fallback = centerline_dist[y][x]

    if left_width is None:
        left_width = fallback

    if right_width is None:
        right_width = fallback

    # Prevent isolated corner measurements from becoming unrealistically large
    max_reasonable = max(fallback * 2.0, fallback + 2.0)

    left_width = min(left_width, max_reasonable)
    right_width = min(right_width, max_reasonable)

    # trajectory_planning_helpers expects:
    # column 0 = right width, column 1 = left width
    track_widths.append(np.array([right_width, left_width]))

print("Using largest closed cycle")
print("centerline points =", len(centerline_points))

first = np.array(centerline_points[0])
last = np.array(centerline_points[-1])

print(
    "first-last pixel distance =",
    np.linalg.norm(first - last)
)


# In[180]:


fig, (ax1,ax2,ax3, ax4) = plt.subplots(1, 4, figsize=(20,5))
ax1.axis('off')
ax2.axis('off')
ax3.axis('off')
ax4.axis('off')

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points[:len(centerline_points)//10]:
	centerline_img[y][x] = 255
ax1.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax1.set_title("First 10% points")

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points[:len(centerline_points)//4]:
	centerline_img[y][x] = 255
ax2.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax2.set_title("First 25% points")

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points[:int(len(centerline_points)/1.4)]:
	centerline_img[y][x] = 255
ax3.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax3.set_title("First 50% points")

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points:
	centerline_img[y][x] = 1000
ax4.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax4.set_title("All points")
fig.tight_layout()


# # Conversion
# Convert into Pandas, and go from pixels to meters, and then shift by the origin.

# In[181]:


track_widths


# In[182]:


track_widths_np = np.array(track_widths)
waypoints = np.array(centerline_points)
print(f"Track widths shape: {track_widths_np.shape}, waypoints shape: {waypoints.shape}")


# In[183]:


# Merge track with waypoints
data = np.concatenate((waypoints, track_widths_np), axis=1)
data.shape


# In[184]:


# load map yaml
with open(map_yaml_path, 'r') as yaml_stream:
    try:
        map_metadata = yaml.safe_load(yaml_stream)
        map_resolution = map_metadata['resolution']
        origin = map_metadata['origin']
    except yaml.YAMLError as ex:
        print(ex)

# calculate map parameters
orig_x = origin[0]
orig_y = origin[1]
# ??? Should be 0
orig_s = np.sin(origin[2])
orig_c = np.cos(origin[2])

# get the distance transform
transformed_data = data
transformed_data *= map_resolution
transformed_data += np.array([orig_x, orig_y, 0, 0])

# Safety margin
transformed_data -= np.array([0, 0, TRACK_WIDTH_MARGIN, TRACK_WIDTH_MARGIN])


# In[185]:


# Uncomment this if you get the following error: raise IOError("At least two spline normals are crossed, check input or increase smoothing factor!")
# transformed_data = transformed_data[::4]


# In[186]:


with open(f"inputs/tracks/{MAP_NAME}.csv", 'wb') as fh:
    np.savetxt(fh, transformed_data, fmt='%0.4f', delimiter=',', header='x_m,y_m,w_tr_right_m,w_tr_left_m')


# Next up, check out `sanity_check.ipynb` to make sure that the centerline generated lines up with the map.

# 
