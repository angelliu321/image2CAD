"""
Image-to-CAD Converter (Phase 1 + Phase 2)
==========================================
Extract colored lines and dots from engineering plan images, convert to DXF.

Phase 1: Color extraction, skeletonization, Hough lines, merging, snapping, filtering.
Phase 2: Scale calibration -- auto-detect scale bar or manual input.

Features:
  - Configurable line & dot colors (presets or custom HSV)
  - Skeletonization (Zhang-Suen) for clean 1px centre-lines
  - Hough line detection + parallel line merging
  - Snap line endpoints to nearest dot centroids
  - Filter: remove dots NOT connected to any line
  - Scale calibration (auto-detect or manual)
  - Multi-layer DXF output with proper CAD colors and real-world units

Usage:
  python image_to_cad.py plan.png --line-colors green --dot-colors orange,blue --output result.dxf
  python image_to_cad.py plan.png --scale auto --output result.dxf
  python image_to_cad.py plan.png --scale "382px=200ft" --output result.dxf
"""

import cv2
import numpy as np
import ezdxf
import argparse
import sys
import math
import re
import csv
import os

try:
    from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

# ======================================================================
# COLOR PRESETS  (name -> (lower_hsv, upper_hsv, autocad_color_index))
# ======================================================================

COLOR_PRESETS = {
    "green":   ([35, 30, 30],   [90, 255, 255],  3),    # ACI green
    "orange":  ([5, 80, 80],    [25, 255, 255],  30),   # ACI orange
    "blue":    ([95, 50, 50],   [135, 255, 255], 5),    # ACI blue
    "red":     ([0, 80, 80],    [10, 255, 255],  1),    # ACI red
    "yellow":  ([20, 80, 80],   [35, 255, 255],  2),    # ACI yellow
    "cyan":    ([80, 50, 50],   [100, 255, 255], 4),    # ACI cyan
    "magenta": ([140, 50, 50],  [170, 255, 255], 6),    # ACI magenta
}

# Debug visualization colors (BGR)
DEBUG_COLORS_BGR = [
    (0, 0, 255),    # red
    (255, 0, 0),    # blue
    (0, 255, 255),  # yellow
    (255, 0, 255),  # magenta
    (0, 165, 255),  # orange
    (255, 255, 0),  # cyan
    (128, 0, 128),  # purple
]


def parse_color(color_str):
    """
    Parse a color string into (name, lower_hsv, upper_hsv, aci_color).
    Accepts preset name (e.g. 'green') or custom:h1,s1,v1,h2,s2,v2
    """
    color_str = color_str.strip().lower()

    if color_str.startswith("custom:"):
        values = color_str.replace("custom:", "").split(",")
        if len(values) != 6:
            print(f"Error: Custom color must have 6 values (h1,s1,v1,h2,s2,v2). Got: {color_str}")
            sys.exit(1)
        vals = [int(v.strip()) for v in values]
        return (color_str, vals[:3], vals[3:], 7)  # ACI color 7 = white for custom

    if color_str not in COLOR_PRESETS:
        print(f"Error: Unknown color '{color_str}'. Available: {', '.join(COLOR_PRESETS.keys())}")
        print(f"  Or use custom:H1,S1,V1,H2,S2,V2")
        sys.exit(1)

    lower, upper, aci = COLOR_PRESETS[color_str]
    return (color_str, lower, upper, aci)


# ======================================================================
# GEOMETRY HELPERS
# ======================================================================

def angle_of(x1, y1, x2, y2):
    """Return angle in degrees [0, 180) -- direction-agnostic."""
    return math.degrees(math.atan2(y2 - y1, x2 - x1)) % 180

def perpendicular_distance(x1, y1, x2, y2, px, py):
    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length == 0:
        return math.hypot(px - x1, py - y1)
    return abs(dy * px - dx * py + x2 * y1 - y2 * x1) / length

def line_midpoint(seg):
    return ((seg[0] + seg[2]) / 2.0, (seg[1] + seg[3]) / 2.0)

def dist_pt(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


# ======================================================================
# MERGE NEARBY PARALLEL LINES
# ======================================================================

def merge_lines(lines, angle_tol=5.0, dist_tol=8.0):
    """Merge nearby parallel line segments into single representative lines."""
    if lines is None or len(lines) == 0:
        return []

    segments = [(float(l[0][0]), float(l[0][1]), float(l[0][2]), float(l[0][3])) for l in lines]
    seg_angle = [(s, angle_of(*s)) for s in segments]
    seg_angle.sort(key=lambda x: x[1])

    # Group by similar angle
    angle_groups = []
    current_group = [seg_angle[0]]
    for i in range(1, len(seg_angle)):
        if abs(seg_angle[i][1] - current_group[0][1]) < angle_tol:
            current_group.append(seg_angle[i])
        else:
            angle_groups.append(current_group)
            current_group = [seg_angle[i]]
    angle_groups.append(current_group)

    # Wrap-around merge (0 deg ~ 179 deg)
    if len(angle_groups) > 1:
        if (180 - angle_groups[-1][0][1] + angle_groups[0][0][1]) < angle_tol:
            angle_groups[0] = angle_groups[-1] + angle_groups[0]
            angle_groups.pop()

    merged = []
    for group in angle_groups:
        segs = [g[0] for g in group]
        used = [False] * len(segs)

        for i in range(len(segs)):
            if used[i]:
                continue
            cluster = [segs[i]]
            used[i] = True
            ref = segs[i]

            for j in range(i + 1, len(segs)):
                if used[j]:
                    continue
                mid = line_midpoint(segs[j])
                d = perpendicular_distance(ref[0], ref[1], ref[2], ref[3], mid[0], mid[1])
                if d < dist_tol:
                    mid_ref = line_midpoint(ref)
                    mid_j = line_midpoint(segs[j])
                    longitudinal = math.hypot(mid_ref[0] - mid_j[0], mid_ref[1] - mid_j[1])
                    max_len = max(
                        math.hypot(ref[2] - ref[0], ref[3] - ref[1]),
                        math.hypot(segs[j][2] - segs[j][0], segs[j][3] - segs[j][1]),
                    )
                    if longitudinal < max_len * 1.5 + dist_tol:
                        cluster.append(segs[j])
                        used[j] = True

            if len(cluster) == 1:
                merged.append(cluster[0])
            else:
                avg_angle = np.mean([angle_of(*s) for s in cluster])
                rad = math.radians(avg_angle)
                dx, dy = math.cos(rad), math.sin(rad)
                all_pts = []
                for s in cluster:
                    all_pts.append((s[0], s[1]))
                    all_pts.append((s[2], s[3]))
                cx = np.mean([p[0] for p in all_pts])
                cy = np.mean([p[1] for p in all_pts])
                projs = [dx * (p[0] - cx) + dy * (p[1] - cy) for p in all_pts]
                t_min, t_max = min(projs), max(projs)
                merged.append((cx + dx * t_min, cy + dy * t_min, cx + dx * t_max, cy + dy * t_max))

    return merged


# ======================================================================
# DOT DETECTION (generic)
# ======================================================================

def detect_dots(hsv_img, lower_hsv, upper_hsv, min_area=3):
    """Detect colored blobs and return (cx, cy, radius, area) list + mask."""
    mask = cv2.inRange(hsv_img, np.array(lower_hsv), np.array(upper_hsv))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    dots = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area:
            continue
        M = cv2.moments(cnt)
        if M["m00"] == 0:
            continue
        cx = M["m10"] / M["m00"]
        cy = M["m01"] / M["m00"]
        radius = math.sqrt(area / math.pi)
        dots.append((cx, cy, radius, area))
    return dots, mask


# ======================================================================
# SCALE CALIBRATION (Phase 2)
# ======================================================================

UNIT_ALIASES = {
    "ft": "ft", "feet": "ft", "foot": "ft", "'": "ft",
    "m": "m", "meter": "m", "meters": "m", "metre": "m",
    "in": "in", "inch": "in", "inches": "in", '"': "in",
    "cm": "cm", "mm": "mm", "yd": "yd", "yard": "yd", "yards": "yd",
}


def parse_scale_string(scale_str):
    """
    Parse a scale string like:
      '382px=200ft'   -> (382.0, 200.0, 'ft')
      '100px=50m'     -> (100.0, 50.0, 'm')
      '756px=600feet' -> (756.0, 600.0, 'ft')
    Returns (pixels, distance, unit) or None on failure.
    """
    scale_str = scale_str.strip().lower().replace(" ", "")
    # Pattern: <number>px=<number><unit>
    m = re.match(r'([\d.]+)px=([\d.]+)(\w+)', scale_str)
    if not m:
        return None
    px = float(m.group(1))
    dist = float(m.group(2))
    unit_raw = m.group(3)
    unit = UNIT_ALIASES.get(unit_raw, unit_raw)
    return (px, dist, unit)


def auto_detect_scale_bar(img, hsv_img):
    """
    Attempt to auto-detect the graphical scale bar in the image.

    Strategy:
      1. Look in the bottom-right quadrant (where scale bars usually are)
      2. Find black/dark horizontal line segments (the scale bar ticks)
      3. Find the longest horizontal cluster = the scale bar line
      4. Measure its pixel length
      5. Try OCR for the distance labels, or return pixel length for user input

    Returns: (bar_length_px, detected_info_str) or (None, reason)
    """
    h, w = img.shape[:2]

    # Focus on bottom-right quadrant
    roi_y1 = int(h * 0.75)
    roi_x1 = int(w * 0.55)
    roi = img[roi_y1:h, roi_x1:w]
    roi_gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

    # Threshold for dark (black) elements -- scale bars are typically black
    _, thresh = cv2.threshold(roi_gray, 80, 255, cv2.THRESH_BINARY_INV)

    # Morphological horizontal emphasis
    h_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (25, 1))
    horizontal = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, h_kernel)

    # Detect horizontal line segments
    lines = cv2.HoughLinesP(horizontal, 1, np.pi / 180,
                             threshold=30, minLineLength=50, maxLineGap=10)

    if lines is None or len(lines) == 0:
        return None, "No horizontal lines found in bottom-right quadrant."

    # Filter for near-horizontal lines (within 3 degrees)
    h_lines = []
    for l in lines:
        x1, y1, x2, y2 = l[0]
        angle = abs(math.degrees(math.atan2(y2 - y1, x2 - x1)))
        if angle < 3 or angle > 177:
            length = math.hypot(x2 - x1, y2 - y1)
            h_lines.append((x1, y1, x2, y2, length))

    if not h_lines:
        return None, "No horizontal lines detected in scale bar region."

    # Find the longest horizontal line (likely the full scale bar)
    h_lines.sort(key=lambda l: l[4], reverse=True)
    best = h_lines[0]
    bar_px = best[4]

    # Look for tick marks (short vertical lines near the scale bar y-position)
    bar_y = (best[1] + best[3]) / 2
    bar_x_min = min(best[0], best[2])
    bar_x_max = max(best[0], best[2])

    # Find vertical ticks
    v_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 8))
    vertical = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, v_kernel)
    v_lines = cv2.HoughLinesP(vertical, 1, np.pi / 180,
                               threshold=10, minLineLength=5, maxLineGap=3)

    tick_xs = []
    if v_lines is not None:
        for l in v_lines:
            vx1, vy1, vx2, vy2 = l[0]
            vx_mid = (vx1 + vx2) / 2
            vy_mid = (vy1 + vy2) / 2
            # Tick must be near the scale bar line vertically and within its x-range
            if abs(vy_mid - bar_y) < 15 and bar_x_min - 5 <= vx_mid <= bar_x_max + 5:
                tick_xs.append(vx_mid)

    tick_xs.sort()

    # Deduplicate ticks that are very close
    if tick_xs:
        deduped = [tick_xs[0]]
        for tx in tick_xs[1:]:
            if tx - deduped[-1] > 10:
                deduped.append(tx)
        tick_xs = deduped

    info = (
        f"Scale bar detected in bottom-right quadrant.\n"
        f"  Bar pixel length: {bar_px:.0f} px\n"
        f"  Bar position (in ROI): x=[{bar_x_min:.0f}, {bar_x_max:.0f}], y={bar_y:.0f}\n"
        f"  Bar position (in image): x=[{bar_x_min + roi_x1:.0f}, {bar_x_max + roi_x1:.0f}], y={bar_y + roi_y1:.0f}\n"
        f"  Tick marks found: {len(tick_xs)}\n"
    )

    if len(tick_xs) >= 2:
        # Calculate average tick spacing
        spacings = [tick_xs[i+1] - tick_xs[i] for i in range(len(tick_xs) - 1)]
        avg_spacing = np.mean(spacings)
        info += f"  Average tick spacing: {avg_spacing:.1f} px\n"
        info += f"  Total span (first to last tick): {tick_xs[-1] - tick_xs[0]:.0f} px\n"
        # Use tick span as a more precise bar measurement
        bar_px = tick_xs[-1] - tick_xs[0]
        info += f"  Using tick span as bar length: {bar_px:.0f} px\n"

    return bar_px, info


def compute_scale_factor(scale_pixels, scale_distance):
    """
    Compute the conversion factor: real_world_units_per_pixel.
    Returns float: multiply pixel coordinates by this to get real-world coords.
    """
    if scale_pixels <= 0:
        return 1.0
    return scale_distance / scale_pixels


# ======================================================================
# TERRAIN Z ASSIGNMENT (Phase 3 addition)
# ======================================================================

def sample_splines(doc):
    """Extract XYZ sample points from all spline entities in a DXF."""
    msp = doc.modelspace()
    points = []
    for e in msp:
        if e.dxftype() == 'SPLINE':
            try:
                pts = list(e.flattening(0.5))
                points.extend(pts)
            except Exception:
                points.extend(list(e.control_points))
    return points

def sample_3dfaces(doc):
    """Extract XYZ points from 3DFACE entities."""
    msp = doc.modelspace()
    points = []
    for e in msp:
        if e.dxftype() == '3DFACE':
            for attr in ['vtx0', 'vtx1', 'vtx2', 'vtx3']:
                v = getattr(e.dxf, attr)
                points.append((v.x, v.y, v.z))
    return points

def sample_mesh(doc):
    """Extract XYZ points from MESH and POLYLINE mesh/3D-polyline entities."""
    msp = doc.modelspace()
    points = []
    for e in msp:
        if e.dxftype() == 'MESH':
            for v in e.vertices:
                points.append(tuple(v))

        elif e.dxftype() == 'POLYLINE':
            # Handle POLYLINE-based poly face meshes and 3D polylines
            # (common export format from Civil 3D TIN surfaces)
            if e.is_poly_face_mesh or e.is_3d_polyline:
                for v in e.vertices:
                    loc = v.dxf.location
                    points.append((loc.x, loc.y, loc.z))

    return points

def sample_lines_with_z(doc):
    """Extract XYZ points from LINE entities that have Z != 0."""
    msp = doc.modelspace()
    points = []
    for e in msp:
        if e.dxftype() == 'LINE':
            s = e.dxf.start
            en = e.dxf.end
            if abs(s.z) > 0.001:
                points.append((s.x, s.y, s.z))
            if abs(en.z) > 0.001:
                points.append((en.x, en.y, en.z))
    return points

def build_interpolator(terrain_dxf_path):
    """Load terrain DXF and build a 2D->Z interpolator."""
    print(f"\n[Terrain] Loading {terrain_dxf_path}...")
    doc = ezdxf.readfile(terrain_dxf_path)
    all_points = []
    all_points.extend(sample_splines(doc))
    all_points.extend(sample_3dfaces(doc))
    all_points.extend(sample_mesh(doc))
    all_points.extend(sample_lines_with_z(doc))

    if not all_points:
        print("  WARNING: No terrain geometry found in DXF. Falling back to Z=0.")
        return lambda x, y: 0.0

    pts = np.array(all_points)
    xy = pts[:, :2]
    z = pts[:, 2]

    _, unique_idx = np.unique(xy, axis=0, return_index=True)
    xy = xy[unique_idx]
    z = z[unique_idx]

    print(f"  Unique terrain points: {len(xy)}")
    print(f"  Z range: [{z.min():.2f}, {z.max():.2f}]")

    if HAS_SCIPY:
        interp = LinearNDInterpolator(xy, z)
        nearest = NearestNDInterpolator(xy, z)
        def query(x, y):
            val = interp(x, y)
            if np.isnan(val):
                val = nearest(x, y)
            return float(val)
        return query
    else:
        print("  WARNING: scipy not installed! Using simple inverse-distance weighting.")
        def query(x, y):
            dists = np.sqrt((xy[:, 0] - x)**2 + (xy[:, 1] - y)**2)
            min_idx = np.argmin(dists)
            if dists[min_idx] < 0.01:
                return float(z[min_idx])
            weights = 1.0 / (dists**2 + 1e-10)
            return float(np.sum(weights * z) / np.sum(weights))
        return query


# ======================================================================
# PHASE 4: 3D VISUALIZATION
# ======================================================================

def render_3d_pipe_network(dxf_path, output_path, terrain_dxf_path=None,
                           figsize=(16, 10), dpi=150):
    """
    Render a 3D visualization of the pipe network from a DXF file.

    Produces a dark-themed 3D view showing:
      - Pipe lines colored by slope gradient
      - Nodes as spheres (orange/blue by layer)
      - Optional terrain surface as a translucent mesh
      - Multiple camera angles saved as separate images
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection
    from matplotlib.colors import Normalize
    import matplotlib.cm as cm

    doc = ezdxf.readfile(dxf_path)
    msp = doc.modelspace()

    # ── Extract entities ──
    lines_3d = []  # (x1,y1,z1, x2,y2,z2, layer)
    circles_3d = []  # (cx,cy,cz, radius, layer)

    for e in msp:
        if e.dxftype() == 'LINE':
            s, en = e.dxf.start, e.dxf.end
            if abs(s.x - en.x) < 0.01 and abs(s.y - en.y) < 0.01:
                continue
            lines_3d.append((s.x, s.y, s.z, en.x, en.y, en.z, e.dxf.layer))
        elif e.dxftype() == 'CIRCLE':
            c = e.dxf.center
            circles_3d.append((c.x, c.y, c.z, e.dxf.radius, e.dxf.layer))

    if not lines_3d and not circles_3d:
        print("[3D Viz] No 3D entities found in DXF.")
        return False

    # ── Dark theme ──
    dark_bg = "#0d1117"
    grid_color = "#21262d"

    fig = plt.figure(figsize=figsize, dpi=dpi, facecolor=dark_bg)
    ax = fig.add_subplot(111, projection='3d', facecolor=dark_bg)

    # Style the 3D axes
    ax.xaxis.pane.set_facecolor(dark_bg)
    ax.yaxis.pane.set_facecolor(dark_bg)
    ax.zaxis.pane.set_facecolor(dark_bg)
    ax.xaxis.pane.set_edgecolor(grid_color)
    ax.yaxis.pane.set_edgecolor(grid_color)
    ax.zaxis.pane.set_edgecolor(grid_color)
    ax.tick_params(colors='#8b949e', labelsize=7)
    ax.set_xlabel('X', color='#8b949e', fontsize=9, labelpad=8)
    ax.set_ylabel('Y', color='#8b949e', fontsize=9, labelpad=8)
    ax.set_zlabel('Z (Elevation)', color='#8b949e', fontsize=9, labelpad=8)
    ax.xaxis.line.set_color(grid_color)
    ax.yaxis.line.set_color(grid_color)
    ax.zaxis.line.set_color(grid_color)

    # Flatten Z-axis for a more realistic/proportional look
    try:
        ax.set_box_aspect((1, 1, 0.3))
    except AttributeError:
        pass

    # ── Optional terrain surface ──
    if terrain_dxf_path and os.path.exists(terrain_dxf_path):
        terrain_doc = ezdxf.readfile(terrain_dxf_path)
        all_pts = []
        all_pts.extend(sample_splines(terrain_doc))
        all_pts.extend(sample_3dfaces(terrain_doc))
        all_pts.extend(sample_mesh(terrain_doc))
        all_pts.extend(sample_lines_with_z(terrain_doc))

        if all_pts:
            pts = np.array(all_pts)
            # Build a grid for surface plot
            from scipy.interpolate import griddata
            xi = np.linspace(pts[:, 0].min(), pts[:, 0].max(), 60)
            yi = np.linspace(pts[:, 1].min(), pts[:, 1].max(), 60)
            XI, YI = np.meshgrid(xi, yi)
            ZI = griddata(pts[:, :2], pts[:, 2], (XI, YI), method='linear')

            # Plot terrain as semi-transparent surface
            ax.plot_surface(
                XI, YI, ZI,
                alpha=0.15, cmap='terrain', edgecolor='none',
                antialiased=True, zorder=1
            )
            # Wireframe for depth perception
            ax.plot_wireframe(
                XI, YI, ZI,
                color='#30363d', linewidth=0.3, alpha=0.3,
                rstride=4, cstride=4, zorder=1
            )

    # ── Draw pipes colored by slope ──
    if lines_3d:
        slopes = []
        for x1, y1, z1, x2, y2, z2, layer in lines_3d:
            horiz = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
            slope = abs(z2 - z1) / horiz * 100 if horiz > 0.01 else 0
            slopes.append(slope)

        max_slope = max(slopes) if slopes else 1
        norm = Normalize(vmin=0, vmax=min(max_slope, 25))
        cmap = cm.get_cmap('RdYlGn_r')  # green=flat, red=steep

        for i, (x1, y1, z1, x2, y2, z2, layer) in enumerate(lines_3d):
            color = cmap(norm(slopes[i]))
            ax.plot(
                [x1, x2], [y1, y2], [z1, z2],
                color=color, linewidth=2.2, alpha=0.9,
                solid_capstyle='round', zorder=5
            )

    # ── Draw nodes ──
    node_colors = {
        'DOTS_ORANGE': '#ff9f43',
        'DOTS_BLUE': '#54a0ff',
        'DOTS_RED': '#ff6b6b',
        'DOTS_YELLOW': '#feca57',
    }
    for cx, cy, cz, r, layer in circles_3d:
        color = node_colors.get(layer, '#ffffff')
        ax.scatter(
            [cx], [cy], [cz],
            s=max(30, r * 3), c=color, alpha=0.95,
            edgecolors='white', linewidths=0.5, zorder=10,
            depthshade=True
        )

    # ── Colorbar for slope ──
    if lines_3d:
        sm = cm.ScalarMappable(cmap=cmap, norm=norm)
        sm.set_array([])
        cbar = plt.colorbar(sm, ax=ax, shrink=0.5, pad=0.08, aspect=20)
        cbar.set_label('Slope %', color='#8b949e', fontsize=9)
        cbar.ax.tick_params(colors='#8b949e', labelsize=7)
        cbar.outline.set_edgecolor('#30363d')

    # ── Title ──
    ax.set_title(
        '3D Pipe Network',
        color='#e6edf3', fontsize=14, fontweight='bold', pad=15
    )

    # ── Camera angle: perspective view ──
    ax.view_init(elev=35, azim=-60)

    plt.tight_layout()
    plt.savefig(output_path, dpi=dpi, facecolor=dark_bg,
                bbox_inches='tight', pad_inches=0.3)

    # ── Save additional views ──
    base, ext = os.path.splitext(output_path)

    # Top-down view
    ax.view_init(elev=80, azim=-90)
    ax.set_title('3D Pipe Network — Top View',
                 color='#e6edf3', fontsize=14, fontweight='bold', pad=15)
    plt.savefig(f"{base}_top{ext}", dpi=dpi, facecolor=dark_bg,
                bbox_inches='tight', pad_inches=0.3)

    # Side view
    ax.view_init(elev=5, azim=-90)
    ax.set_title('3D Pipe Network — Side Profile',
                 color='#e6edf3', fontsize=14, fontweight='bold', pad=15)
    plt.savefig(f"{base}_side{ext}", dpi=dpi, facecolor=dark_bg,
                bbox_inches='tight', pad_inches=0.3)

    plt.close(fig)
    print(f"[Phase 4] 3D visualization saved:")
    print(f"  Perspective: {output_path}")
    print(f"  Top view:    {base}_top{ext}")
    print(f"  Side profile: {base}_side{ext}")
    return True

# ======================================================================
# SNAP + FILTER
# ======================================================================

def snap_lines_to_dots(lines, all_dots, snap_radius=20.0):
    """
    Snap line endpoints to nearest dot centroid within snap_radius.
    all_dots: list of (cx, cy, radius, area, color_name)
    Returns:
      snapped: list of snapped (x1,y1,x2,y2)
      connected_dots: set of dot indices that have at least one line
      line_connections: list of (from_dot_idx_or_None, to_dot_idx_or_None) per line
    """
    snapped = []
    connected_dots = set()
    line_connections = []

    for seg in lines:
        x1, y1, x2, y2 = seg

        # Snap start point
        best_d1, best_i1 = snap_radius, None
        for i, (dx, dy, r, a, c) in enumerate(all_dots):
            d = dist_pt((x1, y1), (dx, dy))
            if d < best_d1:
                best_d1 = d
                best_i1 = i
        if best_i1 is not None:
            x1, y1 = all_dots[best_i1][0], all_dots[best_i1][1]
            connected_dots.add(best_i1)

        # Snap end point
        best_d2, best_i2 = snap_radius, None
        for i, (dx, dy, r, a, c) in enumerate(all_dots):
            d = dist_pt((x2, y2), (dx, dy))
            if d < best_d2:
                best_d2 = d
                best_i2 = i
        if best_i2 is not None:
            x2, y2 = all_dots[best_i2][0], all_dots[best_i2][1]
            connected_dots.add(best_i2)

        snapped.append((x1, y1, x2, y2))
        line_connections.append((best_i1, best_i2))

    return snapped, connected_dots, line_connections


def filter_dots(all_dots, connected_indices):
    """Keep only dots that are connected to at least one line endpoint."""
    return [(i, d) for i, d in enumerate(all_dots) if i in connected_indices]


# ======================================================================
# MAIN PIPELINE
# ======================================================================

def run_pipeline(image_path, output_dxf, line_color_strs, dot_color_strs,
                 snap_radius, merge_angle, merge_dist, min_line_len, no_filter,
                 scale_mode="none", scale_distance=0, scale_unit="ft",
                 terrain_dxf=None):

    print(f"[Step 1] Loading image: {image_path}")
    img = cv2.imread(image_path)
    if img is None:
        print(f"Error: Could not read image at {image_path}")
        sys.exit(1)

    h, w = img.shape[:2]
    print(f"  Image size: {w} x {h} px")
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    # Parse colors
    line_colors = [parse_color(c) for c in line_color_strs.split(",")]
    dot_colors  = [parse_color(c) for c in dot_color_strs.split(",")]

    print(f"  Line colors: {[c[0] for c in line_colors]}")
    print(f"  Dot colors:  {[c[0] for c in dot_colors]}")

    # ── Extract lines (for each line color) ──
    all_merged_lines = []  # list of (segment, color_name, aci_color)

    for color_name, lower, upper, aci in line_colors:
        print(f"\n[Lines] Extracting '{color_name}' lines...")
        mask = cv2.inRange(hsv, np.array(lower), np.array(upper))
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        px_count = cv2.countNonZero(mask)
        print(f"  Pixels: {px_count}")

        if px_count == 0:
            print(f"  No {color_name} pixels found, skipping.")
            continue

        # Skeletonize
        try:
            thinned = cv2.ximgproc.thinning(mask, thinningType=cv2.ximgproc.THINNING_ZHANGSUEN)
            print(f"  Thinned (Zhang-Suen): {cv2.countNonZero(thinned)} skeleton px")
        except Exception:
            print(f"  WARNING: ximgproc unavailable, using morphological skeleton.")
            skel = np.zeros_like(mask)
            element = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
            temp = mask.copy()
            while True:
                eroded = cv2.erode(temp, element)
                opened = cv2.dilate(eroded, element)
                skel = cv2.bitwise_or(skel, cv2.subtract(temp, opened))
                temp = eroded.copy()
                if cv2.countNonZero(temp) == 0:
                    break
            thinned = skel
            print(f"  Skeleton: {cv2.countNonZero(thinned)} px")

        # Save skeleton debug
        skel_path = image_path.rsplit('.', 1)[0] + f'_skeleton_{color_name}.png'
        cv2.imwrite(skel_path, thinned)

        # Hough
        raw = cv2.HoughLinesP(thinned, 1, np.pi / 180, threshold=12,
                               minLineLength=min_line_len, maxLineGap=25)
        raw_count = len(raw) if raw is not None else 0
        print(f"  Raw Hough lines: {raw_count}")

        # Merge
        merged = merge_lines(raw, angle_tol=merge_angle, dist_tol=merge_dist)
        print(f"  After merge: {len(merged)}")

        for seg in merged:
            all_merged_lines.append((seg, color_name, aci))

    print(f"\n  Total lines (all colors): {len(all_merged_lines)}")

    # ── Detect dots (for each dot color) ──
    all_dots = []  # list of (cx, cy, radius, area, color_name, aci_color)
    dot_masks = {}

    for color_name, lower, upper, aci in dot_colors:
        print(f"\n[Dots] Detecting '{color_name}' dots...")
        dots, mask = detect_dots(hsv, lower, upper)
        print(f"  Found: {len(dots)}")
        for i, (cx, cy, r, a) in enumerate(dots):
            print(f"    {color_name.capitalize()} {i+1}: ({cx:.1f}, {cy:.1f})  r={r:.1f}  area={a:.0f}")
            all_dots.append((cx, cy, r, a, color_name, aci))
        dot_masks[color_name] = mask

        # Save mask debug
        mask_path = image_path.rsplit('.', 1)[0] + f'_{color_name}_mask.png'
        cv2.imwrite(mask_path, mask)

    print(f"\n  Total dots (all colors): {len(all_dots)}")

    # ── Prepare dots for snap (convert to 5-tuple) ──
    snap_dots = [(d[0], d[1], d[2], d[3], d[4]) for d in all_dots]

    # ── Snap line endpoints to dots ──
    print(f"\n[Snap] Snapping endpoints (radius={snap_radius}px)...")
    just_segs = [item[0] for item in all_merged_lines]
    snapped_segs, connected_indices, line_connections = snap_lines_to_dots(just_segs, snap_dots, snap_radius)

    # Update line tuples with snapped segments
    snapped_lines = []
    for i, (seg, cname, aci) in enumerate(all_merged_lines):
        snapped_lines.append((snapped_segs[i], cname, aci))

    snap_count = sum(1 for s, o in zip(snapped_segs, just_segs) if s != o)
    print(f"  Lines with corrected endpoints: {snap_count}")
    print(f"  Dots connected to lines: {len(connected_indices)} / {len(all_dots)}")

    # ── Filter unconnected dots ──
    if no_filter:
        print("\n[Filter] --no-filter flag set, keeping ALL dots.")
        filtered_dots = list(enumerate(all_dots))
    else:
        print(f"\n[Filter] Removing dots not connected to any line...")
        before = len(all_dots)
        filtered_dots = [(i, d) for i, d in enumerate(all_dots) if i in connected_indices]
        removed = before - len(filtered_dots)
        print(f"  Kept: {len(filtered_dots)}  |  Removed: {removed}")

    # ── Debug visualization ──
    debug_combined = img.copy()
    # Draw lines
    for seg, cname, aci in snapped_lines:
        x1, y1, x2, y2 = seg
        cv2.line(debug_combined, (int(x1), int(y1)), (int(x2), int(y2)), (255, 255, 0), 1)
    # Draw connected dots
    for idx, d in filtered_dots:
        cx, cy, r, a, cname, aci = d
        bgr = DEBUG_COLORS_BGR[hash(cname) % len(DEBUG_COLORS_BGR)]
        cv2.circle(debug_combined, (int(cx), int(cy)), max(int(r) + 2, 4), bgr, 2)
    debug_path = image_path.rsplit('.', 1)[0] + '_debug_result.png'
    cv2.imwrite(debug_path, debug_combined)
    print(f"  Debug visualization: {debug_path}")

    # ══════════════════════════════════════════════════════════════
    # PHASE 2: SCALE CALIBRATION
    # ══════════════════════════════════════════════════════════════

    scale_factor = 1.0  # default: 1 pixel = 1 DXF unit
    scale_applied = False
    unit_label = "px"

    if scale_mode == "auto":
        print(f"\n[Scale] Auto-detecting scale bar...")
        bar_px, info = auto_detect_scale_bar(img, hsv)
        print(info)

        if bar_px is not None and scale_distance > 0:
            scale_factor = compute_scale_factor(bar_px, scale_distance)
            unit_label = scale_unit
            scale_applied = True
            print(f"  Scale factor: 1 px = {scale_factor:.4f} {unit_label}")
            print(f"  ({bar_px:.0f} px = {scale_distance} {unit_label})")
        elif bar_px is not None:
            print(f"  Scale bar detected ({bar_px:.0f} px), but no --scale-distance provided.")
            print(f"  To apply scale, re-run with: --scale auto --scale-distance <real_distance> --scale-unit ft")
            print(f"  Example: --scale auto --scale-distance 600 --scale-unit ft")
        else:
            print(f"  Auto-detection failed. Use manual scale instead.")

    elif scale_mode != "none":
        # Manual scale: parse "382px=200ft" format
        parsed = parse_scale_string(scale_mode)
        if parsed:
            px, dist, unit = parsed
            scale_factor = compute_scale_factor(px, dist)
            unit_label = unit
            scale_applied = True
            print(f"\n[Scale] Manual scale: {px:.0f} px = {dist} {unit}")
            print(f"  Scale factor: 1 px = {scale_factor:.4f} {unit}")
        else:
            print(f"\n[Scale] WARNING: Could not parse scale '{scale_mode}'.")
            print(f"  Expected format: '382px=200ft' or 'auto'")
            print(f"  Proceeding without scale (pixel units).")

    if scale_applied:
        print(f"\n  Applying scale to all geometry...")
        # Scale sample: show what the image dimensions become
        real_w = w * scale_factor
        real_h = h * scale_factor
        print(f"  Image extent: {real_w:.1f} x {real_h:.1f} {unit_label}")
    else:
        print(f"\n[Scale] No scale applied. DXF units = pixels.")

    # ── Write DXF ──
    print(f"\n[DXF] Writing: {output_dxf}")
    doc = ezdxf.new('R2010')
    msp = doc.modelspace()

    # Set DXF units if scale is applied
    if scale_applied:
        # $INSUNITS: 1=in, 2=ft, 4=mm, 5=cm, 6=m
        unit_map = {"in": 1, "ft": 2, "mm": 4, "cm": 5, "m": 6, "yd": 10}
        if unit_label in unit_map:
            doc.header['$INSUNITS'] = unit_map[unit_label]

    # Helper: apply scale to a coordinate
    def sx(val):
        return round(val * scale_factor, 4)

    # Create line layers
    created_layers = set()
    for _, cname, aci in snapped_lines:
        layer = f"LINES_{cname.upper()}"
        if layer not in created_layers:
            doc.layers.add(layer, color=aci)
            created_layers.add(layer)

    # Create dot layers
    for _, d in filtered_dots:
        cname = d[4]
        aci = d[5]
        layer = f"DOTS_{cname.upper()}"
        if layer not in created_layers:
            doc.layers.add(layer, color=aci)
            created_layers.add(layer)

    # ══════════════════════════════════════════════════════════════
    # TERRAIN Z-ASSIGNMENT (must happen before DXF entity writing)
    # ══════════════════════════════════════════════════════════════

    query_z = lambda x, y: 0.0
    if terrain_dxf:
        print(f"\n[Terrain] Building Terrain Model...")
        if os.path.exists(terrain_dxf):
            query_z = build_interpolator(terrain_dxf)
        else:
            print(f"  WARNING: Terrain file '{terrain_dxf}' not found. Using Z=0.")

    # Pre-compute Z for all filtered dots (used by lines and circles)
    dot_z_lookup = {}  # global_dot_idx -> z_real
    for idx, d in filtered_dots:
        cx, cy = d[0], d[1]
        x_real = sx(cx)
        y_real = -sx(cy)
        z_real = query_z(x_real, y_real)
        dot_z_lookup[idx] = z_real

    # ══════════════════════════════════════════════════════════════
    # DXF ENTITY WRITING (lines, circles, points, labels — all with Z)
    # ══════════════════════════════════════════════════════════════

    # Add lines WITH terrain Z at endpoints
    for li, (seg, cname, aci) in enumerate(snapped_lines):
        x1, y1, x2, y2 = seg
        x1r, y1r = sx(x1), -sx(y1)
        x2r, y2r = sx(x2), -sx(y2)

        # Get Z from connected dot if snapped, otherwise query terrain
        from_idx, to_idx = line_connections[li]
        z1 = dot_z_lookup.get(from_idx, query_z(x1r, y1r)) if from_idx is not None else query_z(x1r, y1r)
        z2 = dot_z_lookup.get(to_idx, query_z(x2r, y2r)) if to_idx is not None else query_z(x2r, y2r)

        msp.add_line(
            (x1r, y1r, z1),
            (x2r, y2r, z2),
            dxfattribs={"layer": f"LINES_{cname.upper()}"},
        )

    # Add circles WITH terrain Z at center
    circle_radius_cad = 5.0 * scale_factor
    for idx, d in filtered_dots:
        cx, cy, r, a, cname, aci = d
        x_real = sx(cx)
        y_real = -sx(cy)
        z_real = dot_z_lookup[idx]
        msp.add_circle(
            center=(x_real, y_real, z_real),
            radius=max(circle_radius_cad, sx(r)),
            dxfattribs={"layer": f"DOTS_{cname.upper()}"},
        )

    # Create layers for points and labels
    if 'POINTS_XYZ' not in created_layers:
        doc.layers.add('POINTS_XYZ', color=7)
        created_layers.add('POINTS_XYZ')
    if 'LABELS' not in created_layers:
        doc.layers.add('LABELS', color=7)
        created_layers.add('LABELS')

    # ══════════════════════════════════════════════════════════════
    # PHASE 3: COORDINATE & CONNECTIVITY EXPORT
    # ══════════════════════════════════════════════════════════════

    # Build coordinate table for all connected dots
    dot_records = []
    for idx, d in filtered_dots:
        cx, cy, r, a, cname, aci = d
        x_real = sx(cx)
        y_real = -sx(cy)
        z_real = dot_z_lookup[idx]
        dot_id = f"{cname.upper()}_{len([dd for dd in dot_records if dd['color'] == cname]) + 1}"
        dot_records.append({
            'id': dot_id,
            'color': cname,
            'x': round(x_real, 4),
            'y': round(y_real, 4),
            'z': round(z_real, 4),
            'radius_px': round(r, 2),
            'area_px': round(a, 0),
            'pixel_x': round(cx, 2),
            'pixel_y': round(cy, 2),
        })

    # Export CSV
    csv_path = output_dxf.rsplit('.', 1)[0] + '_dots.csv'
    print(f"\n[Phase 3] Exporting dot coordinates...")
    print(f"  Total connected dots: {len(dot_records)}")

    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['id', 'color', 'x', 'y', 'z', 'radius_px', 'area_px', 'pixel_x', 'pixel_y'])
        writer.writeheader()
        writer.writerows(dot_records)
    print(f"  CSV exported: {csv_path}")

    # Add point entities + text labels to same doc
    label_height = 3.0 * scale_factor

    for rec in dot_records:
        msp.add_point(
            (rec['x'], rec['y'], rec['z']),
            dxfattribs={'layer': 'POINTS_XYZ'},
        )
        label_text = f"{rec['id']} ({rec['x']:.1f}, {rec['y']:.1f}, {rec['z']:.1f})"
        msp.add_text(
            label_text,
            height=label_height,
            dxfattribs={'layer': 'LABELS'},
        ).set_placement((rec['x'] + label_height, rec['y'] + label_height))

    doc.saveas(output_dxf)
    print(f"  DXF saved with {len(dot_records)} points + labels + 3D lines")

    # ── Export lines.csv (connectivity) ──
    lines_csv_path = output_dxf.rsplit('.', 1)[0] + '_lines.csv'
    print(f"\n[Phase 3] Exporting line connectivity...")

    # Build dot_id lookup: global dot index -> dot_id
    # filtered_dots is list of (global_idx, dot_data)
    # dot_records maps to filtered_dots in order
    idx_to_dotid = {}
    for rec_i, (glob_idx, d) in enumerate(filtered_dots):
        idx_to_dotid[glob_idx] = dot_records[rec_i]['id']

    line_records = []
    for li, (seg, cname, aci) in enumerate(snapped_lines):
        from_idx, to_idx = line_connections[li]
        from_id = idx_to_dotid.get(from_idx, '') if from_idx is not None else ''
        to_id = idx_to_dotid.get(to_idx, '') if to_idx is not None else ''

        x1, y1, x2, y2 = seg
        # Compute scaled length
        length_px = math.hypot(x2 - x1, y2 - y1)
        length_real = round(length_px * scale_factor, 4)

        from_z = 0.0
        to_z = 0.0
        
        # Get Z values from dot_records
        for dot in dot_records:
            if dot['id'] == from_id:
                from_z = dot['z']
            elif dot['id'] == to_id:
                to_z = dot['z']
        
        slope_pct = 0.0
        if length_real > 0 and from_id and to_id:
            slope_pct = ((to_z - from_z) / length_real) * 100

        line_id = f"PIPE_{cname.upper()}_{li + 1}"
        line_records.append({
            'line_id': line_id,
            'color': cname,
            'from_node': from_id,
            'to_node': to_id,
            'length_ft': length_real,
            'from_x': round(sx(x1), 4),
            'from_y': round(-sx(y1), 4),
            'from_z': round(from_z, 4),
            'to_x': round(sx(x2), 4),
            'to_y': round(-sx(y2), 4),
            'to_z': round(to_z, 4),
            'slope_pct': round(slope_pct, 4)
        })

    with open(lines_csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['line_id', 'color', 'from_node', 'to_node',
                                                'length_ft', 'from_x', 'from_y', 'from_z', 'to_x', 'to_y', 'to_z', 'slope_pct'])
        writer.writeheader()
        writer.writerows(line_records)

    connected_lines = [r for r in line_records if r['from_node'] and r['to_node']]
    dangling_lines = [r for r in line_records if not r['from_node'] or not r['to_node']]
    print(f"  Total lines: {len(line_records)}")
    print(f"  Fully connected (both ends snapped): {len(connected_lines)}")
    print(f"  Dangling (one or no end snapped): {len(dangling_lines)}")
    print(f"  Lines CSV exported: {lines_csv_path}")

    # Print connectivity table
    print(f"\n  {'LINE_ID':<22} {'FROM':<15} {'TO':<15} {'LENGTH':>10} {'SLOPE_PCT':>10}")
    print(f"  {'-'*22} {'-'*15} {'-'*15} {'-'*10} {'-'*10}")
    for rec in connected_lines[:20]:  # show first 20
        print(f"  {rec['line_id']:<22} {rec['from_node']:<15} {rec['to_node']:<15} {rec['length_ft']:>10.2f} {rec['slope_pct']:>10.2f}")
    if len(connected_lines) > 20:
        print(f"  ... and {len(connected_lines) - 20} more")

    # Print coordinate table
    print(f"\n  {'ID':<15} {'Color':<8} {'X':>10} {'Y':>10} {'Z':>8} ({unit_label})")
    print(f"  {'-'*15} {'-'*8} {'-'*10} {'-'*10} {'-'*8}")
    for rec in dot_records:
        print(f"  {rec['id']:<15} {rec['color']:<8} {rec['x']:>10.2f} {rec['y']:>10.2f} {rec['z']:>8.2f}")

    # ── Summary ──
    line_counts = {}
    for _, cname, _ in snapped_lines:
        line_counts[cname] = line_counts.get(cname, 0) + 1

    dot_counts = {}
    for _, d in filtered_dots:
        cname = d[4]
        dot_counts[cname] = dot_counts.get(cname, 0) + 1

    print(f"\n{'='*60}")
    print(f"[DONE] Saved to: {output_dxf}")
    if scale_applied:
        print(f"  Scale: 1 px = {scale_factor:.4f} {unit_label}")
        print(f"  DXF units: {unit_label}")
    else:
        print(f"  Scale: none (pixel units)")
    print(f"  Lines:")
    for cname, count in line_counts.items():
        print(f"    LINES_{cname.upper()}: {count}")
    print(f"  Dots (connected only):")
    for cname, count in dot_counts.items():
        print(f"    DOTS_{cname.upper()}: {count}")
    print(f"  Points: {len(dot_records)} (POINTS_XYZ layer)")
    print(f"  Labels: {len(dot_records)} (LABELS layer)")
    print(f"  Dots CSV: {csv_path}")
    print(f"  Lines CSV: {lines_csv_path}")
    print(f"  Connected pipes: {len(connected_lines)} / {len(line_records)}")
    print(f"  Layers: {', '.join(sorted(created_layers | {'POINTS_XYZ', 'LABELS'}))}")
    print(f"{'='*60}")


# ======================================================================
# CLI
# ======================================================================

if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Image-to-CAD: extract colored lines & dots from plan images -> DXF (Phase 1+2)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Color presets: green, orange, blue, red, yellow, cyan, magenta
Custom HSV:   custom:H1,S1,V1,H2,S2,V2

Scale modes:
  --scale none                           No scaling (pixel units, default)
  --scale auto --scale-distance 600 --scale-unit ft   Auto-detect bar, apply 600ft
  --scale "382px=200ft"                  Manual: 382 pixels = 200 feet
  --scale "756px=600ft"                  Manual: 756 pixels = 600 feet

Examples:
  python image_to_cad.py plan.png
  python image_to_cad.py plan.png --scale auto --scale-distance 600 --scale-unit ft
  python image_to_cad.py plan.png --scale "382px=200ft" --output result.dxf
  python image_to_cad.py plan.png --line-colors green --dot-colors orange,blue
        """
    )
    parser.add_argument("image_path", help="Input image file")
    parser.add_argument("--output", default="output.dxf", help="Output DXF file (default: output.dxf)")
    parser.add_argument("--line-colors", default="green", help="Comma-separated line colors (default: green)")
    parser.add_argument("--dot-colors", default="orange,blue", help="Comma-separated dot colors (default: orange,blue)")
    parser.add_argument("--snap-radius", type=float, default=20.0, help="Snap radius in pixels (default: 20)")
    parser.add_argument("--merge-angle", type=float, default=5.0, help="Merge angle tolerance in degrees (default: 5)")
    parser.add_argument("--merge-dist", type=float, default=8.0, help="Merge distance tolerance in pixels (default: 8)")
    parser.add_argument("--min-line-len", type=int, default=12, help="Min line length for Hough detection (default: 12)")
    parser.add_argument("--no-filter", action="store_true", help="Keep unconnected dots (don't filter)")

    # Phase 2: Scale calibration
    parser.add_argument("--scale", default="none",
                        help="Scale mode: 'none', 'auto', or manual like '382px=200ft' (default: none)")
    parser.add_argument("--scale-distance", type=float, default=0,
                        help="Real-world distance for auto scale bar (use with --scale auto)")
    parser.add_argument("--scale-unit", default="ft",
                        help="Unit for scale distance: ft, m, in, cm, mm, yd (default: ft)")

    # Phase 3: Terrain Z
    parser.add_argument("--terrain", default=None,
                        help="Optional terrain DXF file to assign real Z elevations to dots and lines")

    args = parser.parse_args()

    run_pipeline(
        image_path=args.image_path,
        output_dxf=args.output,
        line_color_strs=args.line_colors,
        dot_color_strs=args.dot_colors,
        snap_radius=args.snap_radius,
        merge_angle=args.merge_angle,
        merge_dist=args.merge_dist,
        min_line_len=args.min_line_len,
        no_filter=args.no_filter,
        scale_mode=args.scale,
        scale_distance=args.scale_distance,
        scale_unit=args.scale_unit,
        terrain_dxf=args.terrain,
    )
