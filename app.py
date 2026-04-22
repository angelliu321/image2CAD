"""
GenCAD Web Interface
====================
Flask web server that wraps the image_to_cad.py pipeline.
Upload an engineering plan image → get DXF + CSV files back.
"""

import os
import sys
import uuid
import shutil
import threading
import json
import time
import traceback
from datetime import datetime
from flask import Flask, request, jsonify, send_from_directory, send_file

from core.image_to_cad import run_pipeline

app = Flask(__name__, static_folder="static")
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0  # No caching in dev

# ── Directories ──
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
UPLOAD_DIR = os.path.join(BASE_DIR, "uploads")
OUTPUT_DIR = os.path.join(BASE_DIR, "results")
os.makedirs(UPLOAD_DIR, exist_ok=True)
os.makedirs(OUTPUT_DIR, exist_ok=True)

# ── Job tracking ──
jobs = {}  # job_id -> {status, progress, message, files, error, created_at}
jobs_lock = threading.Lock()


def update_job(job_id, **kwargs):
    with jobs_lock:
        if job_id in jobs:
            jobs[job_id].update(kwargs)


def render_dxf_preview(dxf_path, output_path, line_thickness=1.8):
    """Render a DXF file as colorful lines on a dark background."""
    try:
        import ezdxf
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle as MplCircle
        import matplotlib.patheffects as pe

        doc = ezdxf.readfile(dxf_path)
        msp = doc.modelspace()

        # ── Dark canvas ──
        fig, ax = plt.subplots(figsize=(14, 10), dpi=150)
        dark_bg = "#0d1117"
        fig.patch.set_facecolor(dark_bg)
        ax.set_facecolor(dark_bg)

        # ── Layer → color mapping (neon palette) ──
        neon_palette = {
            "LINES_GREEN":  "#00ff88",
            "LINES_CYAN":   "#00e5ff",
            "LINES_RED":    "#ff4d6a",
            "LINES_MAGENTA":"#ff66ff",
            "DOTS_ORANGE":  "#ff9f43",
            "DOTS_BLUE":    "#54a0ff",
            "DOTS_RED":     "#ff6b6b",
            "DOTS_YELLOW":  "#feca57",
            "POINTS_XYZ":   "#c8d6e5",
            "LABELS":       "#8395a7",
        }
        fallback_colors = ["#00ff88", "#54a0ff", "#ff9f43", "#ff66ff",
                           "#feca57", "#00e5ff", "#ff6b6b", "#a29bfe"]
        fallback_idx = [0]

        def get_color(layer):
            if layer in neon_palette:
                return neon_palette[layer]
            c = fallback_colors[fallback_idx[0] % len(fallback_colors)]
            fallback_idx[0] += 1
            neon_palette[layer] = c
            return c

        # ── Draw entities ──
        drawn_layers = set()

        for entity in msp:
            etype = entity.dxftype()
            layer = entity.dxf.layer
            color = get_color(layer)

            if etype == "LINE":
                s, e = entity.dxf.start, entity.dxf.end
                # Skip zero-length lines
                if abs(s.x - e.x) < 0.01 and abs(s.y - e.y) < 0.01:
                    continue
                ax.plot([s.x, e.x], [s.y, e.y],
                        color=color, linewidth=line_thickness, alpha=0.9, solid_capstyle="round")
                drawn_layers.add(layer)

            elif etype == "CIRCLE":
                cx, cy = entity.dxf.center.x, entity.dxf.center.y
                r = entity.dxf.radius
                circle = MplCircle(
                    (cx, cy), r, fill=True,
                    facecolor=color, edgecolor="white",
                    linewidth=0.6, alpha=0.9, zorder=5
                )
                ax.add_patch(circle)
                drawn_layers.add(layer)

            # Skip POINT and TEXT for cleaner visualization

        ax.set_aspect("equal")
        ax.autoscale()
        ax.axis("off")

        # ── Padding ──
        xlim, ylim = ax.get_xlim(), ax.get_ylim()
        xpad = (xlim[1] - xlim[0]) * 0.06
        ypad = (ylim[1] - ylim[0]) * 0.06
        ax.set_xlim(xlim[0] - xpad, xlim[1] + xpad)
        ax.set_ylim(ylim[0] - ypad, ylim[1] + ypad)

        # ── Legend ──
        legend_items = []
        for layer in sorted(drawn_layers):
            c = get_color(layer)
            # Clean up layer name for display
            label = layer.replace("_", " ").title()
            legend_items.append(plt.Line2D([0], [0], color=c, linewidth=3, label=label))

        if legend_items:
            leg = ax.legend(
                handles=legend_items, loc="upper left",
                fontsize=8, frameon=True, fancybox=True,
                framealpha=0.6, edgecolor="#30363d",
                facecolor="#161b22", labelcolor="white",
            )
            leg.get_frame().set_linewidth(0.5)

        plt.tight_layout(pad=0.5)
        plt.savefig(output_path, dpi=150, facecolor=dark_bg,
                    bbox_inches="tight", pad_inches=0.3)
        plt.close(fig)
        print(f"[GenCAD] DXF preview saved: {output_path}")
        return True

    except Exception as exc:
        print(f"[GenCAD] DXF preview failed: {exc}")
        import traceback as _tb
        _tb.print_exc()
        return False


def run_job(job_id, image_path, job_dir, params):
    """Run the image_to_cad pipeline in a background thread."""
    try:
        update_job(job_id, status="running", message="Starting pipeline...")

        # Build output path
        base_name = os.path.splitext(os.path.basename(image_path))[0]
        output_dxf = os.path.join(job_dir, f"{base_name}.dxf")

        # Copy image to job dir so debug files go there
        job_image = os.path.join(job_dir, os.path.basename(image_path))
        if image_path != job_image:
            shutil.copy2(image_path, job_image)

        update_job(job_id, message="Extracting lines and dots...")

        # Run the pipeline
        run_pipeline(
            image_path=job_image,
            output_dxf=output_dxf,
            line_color_strs=params.get("line_colors", "green"),
            dot_color_strs=params.get("dot_colors", "orange,blue"),
            snap_radius=float(params.get("snap_radius", 20.0)),
            merge_angle=float(params.get("merge_angle", 5.0)),
            merge_dist=float(params.get("merge_dist", 8.0)),
            min_line_len=int(params.get("min_line_len", 12)),
            no_filter=params.get("no_filter", False),
            scale_mode=params.get("scale_mode", "none"),
            scale_distance=float(params.get("scale_distance", 0)),
            scale_unit=params.get("scale_unit", "ft"),
            terrain_dxf=params.get("terrain_dxf", None),
        )

        # ── Generate DXF preview ──
        update_job(job_id, message="Rendering DXF preview...")
        preview_path = os.path.join(job_dir, f"{base_name}_dxf_preview.png")
        line_thickness = float(params.get("line_thickness", 2))
        render_dxf_preview(output_dxf, preview_path, line_thickness=line_thickness)

        # Collect output files
        output_files = []
        for f in os.listdir(job_dir):
            fpath = os.path.join(job_dir, f)
            if os.path.isfile(fpath):
                ext = os.path.splitext(f)[1].lower()
                file_info = {
                    "name": f,
                    "path": fpath,
                    "size": os.path.getsize(fpath),
                    "type": ext,
                }
                output_files.append(file_info)

        # Sort: DXF first, then CSV, then images
        type_order = {".dxf": 0, ".csv": 1, ".png": 2}
        output_files.sort(key=lambda x: (type_order.get(x["type"], 9), x["name"]))

        update_job(
            job_id,
            status="completed",
            message="Pipeline completed successfully!",
            files=output_files,
        )

    except Exception as e:
        tb = traceback.format_exc()
        update_job(
            job_id,
            status="error",
            message=f"Pipeline failed: {str(e)}",
            error=tb,
        )



# ══════════════════════════════════════════════════════════════
# ROUTES
# ══════════════════════════════════════════════════════════════

@app.route("/")
def index():
    return send_from_directory("static", "index.html")


@app.route("/api/upload", methods=["POST"])
def upload():
    """Handle image upload and start processing."""
    if "image" not in request.files:
        return jsonify({"error": "No image file provided"}), 400

    file = request.files["image"]
    if file.filename == "":
        return jsonify({"error": "No file selected"}), 400

    # Validate extension
    allowed = {".png", ".jpg", ".jpeg", ".bmp", ".tiff", ".tif"}
    ext = os.path.splitext(file.filename)[1].lower()
    if ext not in allowed:
        return jsonify({"error": f"Unsupported format: {ext}. Use: {', '.join(allowed)}"}), 400

    # Create job
    job_id = str(uuid.uuid4())[:8]
    job_dir = os.path.join(OUTPUT_DIR, job_id)
    os.makedirs(job_dir, exist_ok=True)

    # Save uploaded file
    safe_name = file.filename.replace(" ", "_")
    upload_path = os.path.join(UPLOAD_DIR, f"{job_id}_{safe_name}")
    file.save(upload_path)

    # Extract parameters from form data
    params = {
        "line_colors": request.form.get("line_colors", "green"),
        "dot_colors": request.form.get("dot_colors", "orange,blue"),
        "snap_radius": request.form.get("snap_radius", "20"),
        "merge_angle": request.form.get("merge_angle", "5"),
        "merge_dist": request.form.get("merge_dist", "8"),
        "min_line_len": request.form.get("min_line_len", "12"),
        "no_filter": request.form.get("no_filter", "false") == "true",
        "scale_mode": request.form.get("scale_mode", "none"),
        "scale_distance": request.form.get("scale_distance", "0"),
        "scale_unit": request.form.get("scale_unit", "ft"),
        "line_thickness": request.form.get("line_thickness", "2"),
    }

    # Handle terrain DXF upload
    terrain_path = None
    if "terrain" in request.files:
        terrain_file = request.files["terrain"]
        if terrain_file.filename:
            terrain_path = os.path.join(job_dir, "terrain.dxf")
            terrain_file.save(terrain_path)
            params["terrain_dxf"] = terrain_path

    # Initialize job
    with jobs_lock:
        jobs[job_id] = {
            "status": "queued",
            "message": "Queued for processing...",
            "files": [],
            "error": None,
            "created_at": datetime.now().isoformat(),
            "image_name": file.filename,
        }

    # Start processing in background thread
    thread = threading.Thread(target=run_job, args=(job_id, upload_path, job_dir, params))
    thread.daemon = True
    thread.start()

    return jsonify({"job_id": job_id, "message": "Processing started"})


@app.route("/api/status/<job_id>")
def status(job_id):
    """Poll job status."""
    with jobs_lock:
        job = jobs.get(job_id)
    if not job:
        return jsonify({"error": "Job not found"}), 404

    # Build safe response (don't expose full paths to frontend)
    resp = {
        "status": job["status"],
        "message": job["message"],
        "image_name": job.get("image_name", ""),
        "files": [],
    }
    if job.get("error"):
        resp["error"] = job["error"]

    for f in job.get("files", []):
        resp["files"].append({
            "name": f["name"],
            "size": f["size"],
            "type": f["type"],
            "download_url": f"/api/download/{job_id}/{f['name']}",
        })

    return jsonify(resp)


@app.route("/api/download/<job_id>/<filename>")
def download(job_id, filename):
    """Download a result file."""
    job_dir = os.path.join(OUTPUT_DIR, job_id)
    fpath = os.path.join(job_dir, filename)
    if not os.path.exists(fpath):
        return jsonify({"error": "File not found"}), 404
    return send_file(fpath, as_attachment=True, download_name=filename)


@app.route("/api/preview/<job_id>/<filename>")
def preview(job_id, filename):
    """Serve an image for preview (not as download)."""
    job_dir = os.path.join(OUTPUT_DIR, job_id)
    fpath = os.path.join(job_dir, filename)
    if not os.path.exists(fpath):
        return jsonify({"error": "File not found"}), 404
    return send_file(fpath, mimetype="image/png")


if __name__ == "__main__":
    print("=" * 60)
    print("  GenCAD — Image to CAD Web Interface")
    print("  Open http://localhost:5000 in your browser")
    print("=" * 60)
    app.run(host="0.0.0.0", port=5000, debug=True)
