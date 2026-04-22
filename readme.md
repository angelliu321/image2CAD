# Image2CAD Full Dish

A complete, standalone pipeline and web application for digitizing 2D engineering plans into 3D CAD networks.

## 🚀 Features

- **Computer Vision Extraction**: Isolates pipes and nodes using HSV color masking and morphological thinning.
- **Vectorization**: Uses Probabilistic Hough Transforms to convert pixels to geometric primitives.
- **Topological Networking**: Snaps elements together using K-D Trees to build a routing graph.
- **3D Terrain Integration**: Projects 2D coordinates onto a 3D TIN (Triangulated Irregular Network) mesh using Delaunay triangulation.
- **Interactive Web UI**: Upload images directly from your browser and view live status updates.
- **Automated Outputs**: Generates 3D DXF files, connectivity CSVs, and rendered 3D gradient maps.

## 🌐 Live Presentations (GitHub Pages)

- **[Pipeline Logic Overview (Interactive Presentation)](https://<your-username>.github.io/image2CAD-full-dish/)**
- **[3D Network Results (Neon Cyber Slide Deck)](https://<your-username>.github.io/image2CAD-full-dish/slides.html)**

## 📦 Setup & Installation

1. Create a virtual environment:
   ```bash
   conda create -n image2cad python=3.10 -y
   conda activate image2cad
   ```

2. Install dependencies:
   ```bash
   pip install -r requirements.txt
   ```

3. Run the Web Server:
   ```bash
   python app.py
   ```

4. Open your browser and navigate to `http://localhost:5000`.

## 📂 Project Structure

- `/core`: The algorithmic brain (`image_to_cad.py`).
- `/static`: The frontend Web UI (HTML, CSS, JS).
- `/docs`: GitHub Pages presentations.
- `/uploads`: Temporary storage for uploaded user images.
- `/results`: Generated outputs (DXF, CSV, PNG).
