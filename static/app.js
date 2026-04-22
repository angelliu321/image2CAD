/**
 * GenCAD — Frontend Application Logic
 * Handles file upload, parameter collection, job polling, and results display.
 */

(function () {
    "use strict";

    // ── DOM Refs ──
    const dropZone = document.getElementById("drop-zone");
    const uploadContent = document.getElementById("upload-content");
    const uploadPreview = document.getElementById("upload-preview");
    const fileInput = document.getElementById("file-input");
    const browseBtn = document.getElementById("browse-btn");
    const previewImg = document.getElementById("preview-img");
    const previewName = document.getElementById("preview-name");
    const previewSize = document.getElementById("preview-size");
    const removeBtn = document.getElementById("remove-btn");
    const submitBtn = document.getElementById("submit-btn");
    const toggleParams = document.getElementById("toggle-params");
    const paramsGrid = document.getElementById("params-grid");
    const statusSection = document.getElementById("status-section");
    const statusMessage = document.getElementById("status-message");
    const progressBar = document.getElementById("progress-bar");
    const resultsSection = document.getElementById("results-section");
    const resultsGrid = document.getElementById("results-grid");
    const errorSection = document.getElementById("error-section");
    const errorMessage = document.getElementById("error-message");
    const errorDetails = document.getElementById("error-details");
    const debugPreview = document.getElementById("debug-preview");
    const debugImg = document.getElementById("debug-img");
    const downloadAllBtn = document.getElementById("download-all-btn");
    const startOverBtn = document.getElementById("start-over-btn");
    const retryBtn = document.getElementById("retry-btn");
    const scaleMode = document.getElementById("scale-mode");
    const scaleExtra = document.getElementById("scale-extra");
    const scaleManual = document.getElementById("scale-manual");

    let selectedFile = null;
    let currentJobId = null;
    let pollTimer = null;

    // ── File Selection ──

    browseBtn.addEventListener("click", () => fileInput.click());
    fileInput.addEventListener("change", (e) => {
        if (e.target.files.length > 0) selectFile(e.target.files[0]);
    });

    // Drag & Drop
    dropZone.addEventListener("dragover", (e) => {
        e.preventDefault();
        dropZone.classList.add("drag-over");
    });
    dropZone.addEventListener("dragleave", () => {
        dropZone.classList.remove("drag-over");
    });
    dropZone.addEventListener("drop", (e) => {
        e.preventDefault();
        dropZone.classList.remove("drag-over");
        if (e.dataTransfer.files.length > 0) selectFile(e.dataTransfer.files[0]);
    });

    function selectFile(file) {
        const ext = file.name.split(".").pop().toLowerCase();
        const allowed = ["png", "jpg", "jpeg", "bmp", "tiff", "tif"];
        if (!allowed.includes(ext)) {
            alert(`Unsupported format: .${ext}\nUse: ${allowed.join(", ")}`);
            return;
        }
        selectedFile = file;
        showPreview(file);
        submitBtn.disabled = false;
    }

    function showPreview(file) {
        const reader = new FileReader();
        reader.onload = (e) => {
            previewImg.src = e.target.result;
            previewName.textContent = file.name;
            previewSize.textContent = formatSize(file.size);
            uploadContent.style.display = "none";
            uploadPreview.style.display = "flex";
        };
        reader.readAsDataURL(file);
    }

    removeBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        clearFile();
    });

    function clearFile() {
        selectedFile = null;
        fileInput.value = "";
        uploadContent.style.display = "flex";
        uploadPreview.style.display = "none";
        submitBtn.disabled = true;
    }

    // ── Parameters ──

    // Toggle params panel
    toggleParams.addEventListener("click", () => {
        const collapsed = paramsGrid.classList.toggle("collapsed");
        toggleParams.classList.toggle("collapsed", collapsed);
    });

    // Range sliders
    document.querySelectorAll(".range-input").forEach((input) => {
        const valSpan = document.getElementById(input.id + "-val");
        input.addEventListener("input", () => {
            valSpan.textContent = input.value;
        });
    });

    // Reset detection sliders to defaults
    const resetDetectionBtn = document.getElementById("reset-detection");
    if (resetDetectionBtn) {
        const defaults = {
            "snap-radius": 20,
            "min-line-len": 12,
            "merge-angle": 5,
            "merge-dist": 8,
            "line-thickness": 2,
        };
        resetDetectionBtn.addEventListener("click", () => {
            Object.entries(defaults).forEach(([id, val]) => {
                const slider = document.getElementById(id);
                const valSpan = document.getElementById(id + "-val");
                if (slider && valSpan) {
                    slider.value = val;
                    valSpan.textContent = val;
                }
            });
        });
    }

    // Color chips
    function setupColorChips(containerId, hiddenId) {
        const container = document.getElementById(containerId);
        const hidden = document.getElementById(hiddenId);
        container.querySelectorAll(".color-chip").forEach((chip) => {
            chip.addEventListener("click", () => {
                chip.classList.toggle("active");
                const active = container.querySelectorAll(".color-chip.active");
                const values = Array.from(active).map((c) => c.dataset.color);
                hidden.value = values.join(",");
            });
        });
    }
    setupColorChips("line-color-chips", "line-colors");
    setupColorChips("dot-color-chips", "dot-colors");

    // Scale mode toggle
    scaleMode.addEventListener("change", () => {
        scaleExtra.style.display = scaleMode.value === "auto" ? "grid" : "none";
        scaleManual.style.display = scaleMode.value === "manual" ? "grid" : "none";
    });

    // ── Submit ──

    submitBtn.addEventListener("click", async () => {
        if (!selectedFile) return;

        const formData = new FormData();
        formData.append("image", selectedFile);
        formData.append("line_colors", document.getElementById("line-colors").value);
        formData.append("dot_colors", document.getElementById("dot-colors").value);
        formData.append("snap_radius", document.getElementById("snap-radius").value);
        formData.append("min_line_len", document.getElementById("min-line-len").value);
        formData.append("merge_angle", document.getElementById("merge-angle").value);
        formData.append("merge_dist", document.getElementById("merge-dist").value);
        formData.append("line_thickness", document.getElementById("line-thickness").value);

        // Scale
        const sv = scaleMode.value;
        if (sv === "auto") {
            formData.append("scale_mode", "auto");
            formData.append("scale_distance", document.getElementById("scale-distance").value);
            formData.append("scale_unit", document.getElementById("scale-unit").value);
        } else if (sv === "manual") {
            const scaleStr = document.getElementById("scale-string").value.trim();
            if (scaleStr) formData.append("scale_mode", scaleStr);
            else formData.append("scale_mode", "none");
        } else {
            formData.append("scale_mode", "none");
        }

        // Show processing UI
        submitBtn.disabled = true;
        statusSection.style.display = "block";
        resultsSection.style.display = "none";
        errorSection.style.display = "none";
        statusSection.scrollIntoView({ behavior: "smooth", block: "center" });
        setProgress(10);
        setPipelineStep("upload");

        try {
            const resp = await fetch("/api/upload", { method: "POST", body: formData });
            const data = await resp.json();
            if (!resp.ok) throw new Error(data.error || "Upload failed");

            currentJobId = data.job_id;
            setProgress(20);
            setPipelineStep("extract");
            startPolling(data.job_id);
        } catch (err) {
            showError("Upload failed", err.message);
        }
    });

    // ── Polling ──

    function startPolling(jobId) {
        pollTimer = setInterval(async () => {
            try {
                const resp = await fetch(`/api/status/${jobId}`);
                const data = await resp.json();

                statusMessage.textContent = data.message;

                if (data.message.includes("Extracting")) {
                    setProgress(40);
                    setPipelineStep("extract");
                } else if (data.message.includes("Scale") || data.message.includes("scale")) {
                    setProgress(60);
                    setPipelineStep("scale");
                } else if (data.message.includes("export") || data.message.includes("Export")) {
                    setProgress(80);
                    setPipelineStep("export");
                }

                if (data.status === "completed") {
                    clearInterval(pollTimer);
                    setProgress(100);
                    setPipelineStep("done");
                    setTimeout(() => showResults(data), 600);
                } else if (data.status === "error") {
                    clearInterval(pollTimer);
                    showError(data.message, data.error || "");
                }
            } catch (err) {
                // Network error, keep polling
            }
        }, 800);
    }

    function setProgress(pct) {
        progressBar.style.width = pct + "%";
    }

    function setPipelineStep(activeStep) {
        const steps = document.querySelectorAll(".pipeline-step");
        const order = ["upload", "extract", "scale", "export", "done"];
        const activeIdx = order.indexOf(activeStep);
        steps.forEach((s, i) => {
            s.classList.remove("active", "done");
            if (i < activeIdx) s.classList.add("done");
            else if (i === activeIdx) s.classList.add("active");
        });
    }

    // ── Reliable Download ──

    function downloadFile(url, filename) {
        console.log("[GenCAD] Downloading:", filename, "from", url);
        
        // Method 1: Hidden iframe — most reliable for same-origin attachment downloads
        try {
            const iframe = document.createElement("iframe");
            iframe.style.display = "none";
            iframe.src = url;
            document.body.appendChild(iframe);
            // Clean up after download starts
            setTimeout(() => {
                document.body.removeChild(iframe);
            }, 10000);
            console.log("[GenCAD] Download triggered via iframe for:", filename);
        } catch (err) {
            console.error("[GenCAD] Iframe download failed, using fallback:", err);
            // Fallback: direct navigation
            window.location.href = url;
        }
    }

    // ── Results ──

    function showResults(data) {
        statusSection.style.display = "none";
        resultsSection.style.display = "block";
        resultsSection.scrollIntoView({ behavior: "smooth", block: "start" });

        // Re-enable the submit button so user can adjust sliders and regenerate
        submitBtn.disabled = false;
        submitBtn.textContent = "Regenerate CAD Files";

        resultsGrid.innerHTML = "";
        let dxfPreviewFile = null;
        let debugFile = null;

        // Find DXF preview (preferred) or debug image for preview
        data.files.forEach((f) => {
            if (f.name.includes("dxf_preview")) dxfPreviewFile = f;
            else if (f.name.includes("debug_result")) debugFile = f;
        });

        // Use DXF preview if available, otherwise fall back to debug image
        const previewFile = dxfPreviewFile || debugFile;

        // Only show DXF and CSV as downloadable results
        currentFiles = data.files.filter(
            (f) => f.type === ".dxf" || f.type === ".csv"
        );

        currentFiles.forEach((f) => {
            const card = document.createElement("div");
            card.className = "result-card";
            card.style.cursor = "pointer";

            const typeClass = f.type.replace(".", "");
            card.innerHTML = `
                <div class="result-icon ${typeClass}">${f.type.replace(".", "").toUpperCase()}</div>
                <div class="result-name">${f.name}</div>
                <div class="result-size">${formatSize(f.size)}</div>
            `;

            // Click to download via iframe
            card.addEventListener("click", () => {
                downloadFile(f.download_url, f.name);
            });

            resultsGrid.appendChild(card);
        });

        // Show DXF preview
        if (previewFile) {
            debugPreview.style.display = "block";
            debugImg.src = previewFile.download_url.replace("/download/", "/preview/");
        } else {
            debugPreview.style.display = "none";
        }
    }

    // ── Download All ──
    let currentFiles = [];
    downloadAllBtn.addEventListener("click", async () => {
        if (currentFiles.length === 0) return;
        for (let i = 0; i < currentFiles.length; i++) {
            await downloadFile(currentFiles[i].download_url, currentFiles[i].name);
            // Small delay between downloads to avoid browser throttling
            await new Promise((r) => setTimeout(r, 400));
        }
    });

    // ── Error ──

    function showError(msg, details) {
        statusSection.style.display = "none";
        resultsSection.style.display = "none";
        errorSection.style.display = "block";
        errorMessage.textContent = msg;
        errorDetails.textContent = details;
        submitBtn.disabled = false;
        errorSection.scrollIntoView({ behavior: "smooth", block: "center" });
    }

    // ── Start Over / Retry ──

    startOverBtn.addEventListener("click", resetAll);
    retryBtn.addEventListener("click", resetAll);

    function resetAll() {
        clearFile();
        statusSection.style.display = "none";
        resultsSection.style.display = "none";
        errorSection.style.display = "none";
        setProgress(0);
        submitBtn.disabled = true;
        submitBtn.textContent = "Generate CAD Files";
        currentJobId = null;
        if (pollTimer) clearInterval(pollTimer);
        window.scrollTo({ top: 0, behavior: "smooth" });
    }

    // ── Utils ──

    function formatSize(bytes) {
        if (bytes < 1024) return bytes + " B";
        if (bytes < 1024 * 1024) return (bytes / 1024).toFixed(1) + " KB";
        return (bytes / (1024 * 1024)).toFixed(1) + " MB";
    }
})();
