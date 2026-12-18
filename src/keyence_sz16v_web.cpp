// Keyence SZ-16V USB driver with embedded WebSockets server and HTML5 web dashboard.
// Zero OpenCV dependencies. Extremely lightweight.
//
// Build:  make
// Run:    ./keyence_sz16v_web          (starts web server at http://localhost:8080)
//         ./keyence_sz16v_web --replay test2 (replay recorded data to web viewer)
//         ./keyence_sz16v_web --text   (logs status to stdout, no GUI)

#include <libusb-1.0/libusb.h>
#include <openssl/sha.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <fcntl.h>

#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <fstream>
#include <vector>
#include <thread>
#include <mutex>
#include <sstream>
#include <iomanip>
#include <algorithm>

// ─────────────────────────── Embedded HTML5 Dashboard ────────────────────────
static const char* INDEX_HTML = R"html(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Keyence SZ-16V Digital Twin</title>
    <link href="https://fonts.googleapis.com/css2?family=Outfit:wght@300;400;600;800&family=JetBrains+Mono:wght@400;700&display=swap" rel="stylesheet">
    <style>
        :root {
            --bg-color: #0c0912;
            --card-bg: #151122;
            --text-color: #f1ecfb;
            --accent-green: #00ff88;
            --accent-pink: #ff2a85;
            --accent-blue: #00d2ff;
            --accent-amber: #ffaa00;
            --grid-color: rgba(147, 112, 219, 0.12);
            --ring-color: rgba(147, 112, 219, 0.2);
            --active-accent: var(--accent-green);
        }

        * {
            box-sizing: border-box;
            margin: 0;
            padding: 0;
            user-select: none;
        }

        body {
            font-family: 'Outfit', sans-serif;
            background-color: var(--bg-color);
            color: var(--text-color);
            overflow: hidden;
            height: 100vh;
            display: flex;
            flex-direction: column;
        }

        header {
            display: flex;
            justify-content: space-between;
            align-items: center;
            padding: 18px 32px;
            background: linear-gradient(180deg, rgba(21,17,34,0.8) 0%, rgba(12,9,18,0) 100%);
            border-bottom: 1px solid rgba(255, 255, 255, 0.03);
            backdrop-filter: blur(10px);
            z-index: 10;
        }

        .logo-section h1 {
            font-size: 22px;
            font-weight: 800;
            letter-spacing: 1.5px;
            background: linear-gradient(90deg, #fff 0%, #a291cf 100%);
            -webkit-background-clip: text;
            -webkit-text-fill-color: transparent;
            display: flex;
            align-items: center;
            gap: 10px;
        }

        .logo-section span {
            font-size: 11px;
            font-weight: 400;
            color: var(--active-accent);
            border: 1px solid var(--active-accent);
            padding: 2px 8px;
            border-radius: 20px;
            text-transform: uppercase;
            box-shadow: 0 0 10px rgba(0, 255, 136, 0.15);
            transition: all 0.3s ease;
        }

        .connection-status {
            display: flex;
            align-items: center;
            gap: 12px;
        }

        .badge {
            font-size: 12px;
            font-weight: 600;
            padding: 6px 14px;
            border-radius: 6px;
            letter-spacing: 0.5px;
            display: flex;
            align-items: center;
            gap: 8px;
        }

        .badge::before {
            content: '';
            display: inline-block;
            width: 8px;
            height: 8px;
            border-radius: 50%;
        }

        .badge-success {
            background-color: rgba(0, 255, 136, 0.1);
            color: var(--accent-green);
            border: 1px solid rgba(0, 255, 136, 0.2);
        }
        .badge-success::before {
            background-color: var(--accent-green);
            animation: pulse 1.8s infinite;
        }

        .badge-warning {
            background-color: rgba(255, 170, 0, 0.1);
            color: var(--accent-amber);
            border: 1px solid rgba(255, 170, 0, 0.2);
        }
        .badge-warning::before {
            background-color: var(--accent-amber);
        }

        @keyframes pulse {
            0% { transform: scale(0.9); opacity: 0.6; }
            50% { transform: scale(1.3); opacity: 1; box-shadow: 0 0 12px var(--active-accent); }
            100% { transform: scale(0.9); opacity: 0.6; }
        }

        main {
            flex: 1;
            display: flex;
            position: relative;
            overflow: hidden;
        }

        .viewer-container {
            flex: 1;
            position: relative;
            background: radial-gradient(circle at center, #181328 0%, #0c0912 100%);
            display: flex;
            justify-content: center;
            align-items: center;
        }

        canvas {
            display: block;
            cursor: grab;
        }
        canvas:active {
            cursor: grabbing;
        }

        .control-panel {
            position: absolute;
            bottom: 24px;
            left: 24px;
            background: rgba(21, 17, 34, 0.85);
            border: 1px solid rgba(255, 255, 255, 0.05);
            border-radius: 12px;
            padding: 16px;
            display: flex;
            flex-direction: column;
            gap: 12px;
            backdrop-filter: blur(16px);
            box-shadow: 0 12px 40px rgba(0, 0, 0, 0.5);
            z-index: 5;
            min-width: 200px;
        }

        .control-group {
            display: flex;
            flex-direction: column;
            gap: 6px;
        }

        .control-group label {
            font-size: 11px;
            font-weight: 600;
            color: #8c82a5;
            text-transform: uppercase;
            letter-spacing: 0.8px;
        }

        .btn-row {
            display: flex;
            gap: 8px;
        }

        .btn {
            background: rgba(255, 255, 255, 0.03);
            border: 1px solid rgba(255, 255, 255, 0.08);
            color: var(--text-color);
            padding: 8px 12px;
            border-radius: 6px;
            font-size: 12px;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.2s ease;
            flex: 1;
            text-align: center;
        }

        .btn:hover {
            background: rgba(255, 255, 255, 0.08);
            border-color: rgba(255, 255, 255, 0.15);
        }

        .btn-active {
            background: rgba(147, 112, 219, 0.25) !important;
            border-color: rgba(147, 112, 219, 0.5) !important;
            color: #d8c7ff !important;
        }

        .theme-selector {
            display: flex;
            gap: 8px;
            margin-top: 4px;
        }

        .theme-dot {
            width: 20px;
            height: 20px;
            border-radius: 50%;
            cursor: pointer;
            border: 2px solid transparent;
            transition: transform 0.2s ease;
        }

        .theme-dot:hover {
            transform: scale(1.15);
        }

        .theme-dot.selected {
            border-color: #fff;
            transform: scale(1.15);
        }

        .theme-green { background-color: var(--accent-green); }
        .theme-pink { background-color: var(--accent-pink); }
        .theme-blue { background-color: var(--accent-blue); }
        .theme-amber { background-color: var(--accent-amber); }

        .sidebar {
            width: 340px;
            background-color: var(--card-bg);
            border-left: 1px solid rgba(255, 255, 255, 0.04);
            padding: 32px;
            display: flex;
            flex-direction: column;
            gap: 28px;
            z-index: 5;
            box-shadow: -10px 0 30px rgba(0, 0, 0, 0.25);
        }

        .sidebar-header h2 {
            font-size: 18px;
            font-weight: 600;
            letter-spacing: 0.5px;
            margin-bottom: 4px;
        }

        .sidebar-header p {
            font-size: 12px;
            color: #8c82a5;
        }

        .stats-grid {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 16px;
        }

        .stat-card {
            background: rgba(255, 255, 255, 0.02);
            border: 1px solid rgba(255, 255, 255, 0.04);
            border-radius: 10px;
            padding: 16px;
            display: flex;
            flex-direction: column;
            gap: 4px;
        }

        .stat-card .label {
            font-size: 11px;
            color: #8c82a5;
            text-transform: uppercase;
            letter-spacing: 0.5px;
            font-weight: 600;
        }

        .stat-card .value {
            font-family: 'JetBrains Mono', monospace;
            font-size: 20px;
            font-weight: 700;
            color: var(--active-accent);
            text-shadow: 0 0 10px rgba(0, 255, 136, 0.05);
            transition: color 0.3s ease;
        }

        .system-status-card {
            grid-column: 1 / span 2;
            background: linear-gradient(135deg, rgba(0, 255, 136, 0.04) 0%, rgba(21, 17, 34, 0.3) 100%);
            border: 1px solid rgba(0, 255, 136, 0.1);
            border-radius: 10px;
            padding: 16px;
            display: flex;
            align-items: center;
            justify-content: space-between;
            transition: all 0.3s ease;
        }

        .system-status-card.fault {
            background: linear-gradient(135deg, rgba(255, 42, 133, 0.04) 0%, rgba(21, 17, 34, 0.3) 100%);
            border: 1px solid rgba(255, 42, 133, 0.15);
        }

        .status-info {
            display: flex;
            flex-direction: column;
            gap: 2px;
        }

        .status-title {
            font-size: 13px;
            font-weight: 600;
            text-transform: uppercase;
            letter-spacing: 0.5px;
        }

        .status-desc {
            font-size: 11px;
            color: #8c82a5;
        }

        .status-indicator {
            width: 14px;
            height: 14px;
            border-radius: 50%;
            background-color: var(--accent-green);
            box-shadow: 0 0 10px var(--accent-green);
            transition: all 0.3s ease;
        }

        .status-indicator.fault {
            background-color: var(--accent-pink);
            box-shadow: 0 0 10px var(--accent-pink);
        }

        .angle-info {
            border-top: 1px solid rgba(255, 255, 255, 0.05);
            padding-top: 24px;
            display: flex;
            flex-direction: column;
            gap: 12px;
        }

        .angle-info h3 {
            font-size: 12px;
            text-transform: uppercase;
            letter-spacing: 0.8px;
            color: #8c82a5;
        }

        .angle-bar-container {
            display: flex;
            flex-direction: column;
            gap: 6px;
        }

        .angle-labels {
            display: flex;
            justify-content: space-between;
            font-size: 10px;
            font-family: 'JetBrains Mono', monospace;
            color: #6a6080;
        }

        .angle-bar {
            height: 4px;
            background: rgba(255,255,255,0.05);
            border-radius: 20px;
            position: relative;
            overflow: hidden;
        }

        .angle-fill {
            height: 100%;
            width: 75%; /* maps to 270 degrees out of 360 */
            background: linear-gradient(90deg, transparent 0%, var(--active-accent) 100%);
            position: absolute;
            left: 12.5%; /* centered */
            border-radius: 20px;
            transition: background 0.3s ease;
        }


        .footer {
            position: absolute;
            bottom: 16px;
            right: 364px;
            font-size: 11px;
            color: #5b5370;
            z-index: 5;
        }
    </style>
</head>
<body>

    <header>
        <div class="logo-section">
            <h1>KEYENCE SZ-16V <span id="mode-badge">Live</span></h1>
        </div>
        <div class="connection-status">
            <div id="status-badge" class="badge badge-warning">CONNECTING...</div>
        </div>
    </header>

    <main>
        <div class="viewer-container" id="viewer-parent">
            <canvas id="radar-canvas"></canvas>

            <div class="control-panel">
                <div class="control-group">
                    <label>View Controls</label>
                    <div class="btn-row">
                        <button class="btn" id="btn-zoom-in">+</button>
                        <button class="btn" id="btn-zoom-out">-</button>
                        <button class="btn" id="btn-auto">FIT</button>
                    </div>
                </div>
                <div class="control-group">
                    <label>Render Mode</label>
                    <div class="btn-row">
                        <button class="btn btn-active" id="btn-lines">LINES</button>
                        <button class="btn btn-active" id="btn-trails">TRAILS</button>
                    </div>
                </div>
                <div class="control-group">
                    <label>Visual Theme</label>
                    <div class="theme-selector">
                        <div class="theme-dot theme-green selected" data-theme="green"></div>
                        <div class="theme-pink" data-theme="pink"></div>
                        <div class="theme-blue" data-theme="blue"></div>
                        <div class="theme-amber" data-theme="amber"></div>
                    </div>
                </div>
            </div>

            <div class="footer">Drag to Pan • Scroll to Zoom</div>
        </div>

        <div class="sidebar">
            <div class="sidebar-header">
                <h2>Diagnostics</h2>
                <p>Scanner telemetry and live measurements</p>
            </div>

            <div class="stats-grid">
                <div id="system-card" class="system-status-card">
                    <div class="status-info">
                        <div id="sys-title" class="status-title">System OK</div>
                        <div id="sys-desc" class="status-desc">Device is scanning normally</div>
                    </div>
                    <div id="sys-indicator" class="status-indicator"></div>
                </div>

                <div class="stat-card">
                    <span class="label">FPS</span>
                    <span id="stat-fps" class="value">0.0</span>
                </div>
                <div class="stat-card">
                    <span class="label">Avg Dist</span>
                    <span id="stat-avg" class="value">0mm</span>
                </div>
                <div class="stat-card">
                    <span class="label">Points</span>
                    <span id="stat-pts" class="value">0/750</span>
                </div>
                <div class="stat-card">
                    <span class="label">Status Word</span>
                    <span id="stat-status" class="value">0x0000</span>
                </div>
            </div>

            <div class="angle-info">
                <h3>Scanner Arc (270°)</h3>
                <div class="angle-bar-container">
                    <div class="angle-bar">
                        <div class="angle-fill" id="angle-fill-bar"></div>
                    </div>
                    <div class="angle-labels">
                        <span>-45°</span>
                        <span>0° (Front)</span>
                        <span>225°</span>
                    </div>
                </div>
            </div>


        </div>
    </main>

    <script>
        const canvas = document.getElementById('radar-canvas');
        const ctx = canvas.getContext('2d');
        const parent = document.getElementById('viewer-parent');

        // Config variables
        const START_DEG = -45;
        const SCAN_DEG = 270;
        const NO_DETECT_MM = 7500;

        let zoom = 0.12; // pixels per mm
        let panX = 0;
        let panY = 0;
        let isDragging = false;
        let startX, startY;
        let renderLines = true;
        let renderTrails = true;
        let activeTheme = 'green';

        // Historical buffers for trails
        const maxHistory = 4;
        let frameHistory = [];

        // Center origin point on resize
        function resize() {
            canvas.width = parent.clientWidth;
            canvas.height = parent.clientHeight;
            draw();
        }
        window.addEventListener('resize', resize);

        // Zoom / Pan event handlers
        canvas.addEventListener('mousedown', (e) => {
            isDragging = true;
            startX = e.clientX - panX;
            startY = e.clientY - panY;
        });

        window.addEventListener('mouseup', () => isDragging = false);

        canvas.addEventListener('mousemove', (e) => {
            if (!isDragging) return;
            panX = e.clientX - startX;
            panY = e.clientY - startY;
            draw();
        });

        canvas.addEventListener('wheel', (e) => {
            e.preventDefault();
            if (e.deltaY < 0) {
                zoom = Math.min(zoom * 1.15, 2.0);
            } else {
                zoom = Math.max(zoom / 1.15, 0.01);
            }
            draw();
        });

        // Theme Configuration
        const themes = {
            green: {
                accent: '#00ff88',
                glow: 'rgba(0, 255, 136, 0.2)',
                gradient: (d, max) => {
                    const t = Math.min(d / max, 1);
                    return `hsl(${140 - t * 100}, 100%, 50%)`;
                }
            },
            pink: {
                accent: '#ff2a85',
                glow: 'rgba(255, 42, 133, 0.2)',
                gradient: (d, max) => {
                    const t = Math.min(d / max, 1);
                    return `hsl(${330 + t * 45}, 100%, 55%)`;
                }
            },
            blue: {
                accent: '#00d2ff',
                glow: 'rgba(0, 210, 255, 0.2)',
                gradient: (d, max) => {
                    const t = Math.min(d / max, 1);
                    return `hsl(${200 - t * 80}, 100%, 50%)`;
                }
            },
            amber: {
                accent: '#ffaa00',
                glow: 'rgba(255, 170, 0, 0.2)',
                gradient: (d, max) => {
                    const t = Math.min(d / max, 1);
                    return `hsl(${35 + t * 40}, 100%, 50%)`;
                }
            }
        };

        function changeTheme(themeName) {
            activeTheme = themeName;
            const root = document.documentElement;
            const config = themes[themeName];
            root.style.setProperty('--active-accent', config.accent);
            document.querySelectorAll('.theme-selector div').forEach(el => {
                if (el.getAttribute('data-theme') === themeName) {
                    el.classList.add('selected');
                } else {
                    el.classList.remove('selected');
                }
            });
            draw();
        }

        document.querySelectorAll('.theme-selector div').forEach(el => {
            el.addEventListener('click', () => changeTheme(el.getAttribute('data-theme')));
        });

        document.getElementById('btn-lines').addEventListener('click', (e) => {
            renderLines = !renderLines;
            e.target.classList.toggle('btn-active', renderLines);
            draw();
        });

        document.getElementById('btn-trails').addEventListener('click', (e) => {
            renderTrails = !renderTrails;
            e.target.classList.toggle('btn-active', renderTrails);
            draw();
        });

        document.getElementById('btn-zoom-in').addEventListener('click', () => { zoom = Math.min(zoom * 1.3, 2.0); draw(); });
        document.getElementById('btn-zoom-out').addEventListener('click', () => { zoom = Math.max(zoom / 1.3, 0.01); draw(); });
        document.getElementById('btn-auto').addEventListener('click', () => {
            panX = 0;
            panY = canvas.height * 0.15; // Shift scanner downwards in viewport
            zoom = (canvas.height * 0.6) / NO_DETECT_MM;
            draw();
        });

        // Parse distance array to 2D Cartesian points
        function parseDist(dist) {
            const pts = [];
            const n = dist.length;
            for (let i = 0; i < n; ++i) {
                const d = dist[i];
                if (d === 0 || d > NO_DETECT_MM) continue;
                const ang = (START_DEG + i * SCAN_DEG / (n - 1)) * Math.PI / 180;
                pts.push({
                    x: d * Math.cos(ang),
                    y: d * Math.sin(ang),
                    d: d,
                    ang: (START_DEG + i * SCAN_DEG / (n - 1))
                });
            }
            return pts;
        }

        let lastFrameData = null;

        function handleFrame(data) {
            // Update stats
            document.getElementById('stat-fps').textContent = data.fps.toFixed(1);
            document.getElementById('stat-status').textContent = '0x' + data.status.toString(16).toUpperCase().padStart(4, '0');

            // Set system status based on status word
            const sysCard = document.getElementById('system-card');
            const sysIndicator = document.getElementById('sys-indicator');
            const sysTitle = document.getElementById('sys-title');
            const sysDesc = document.getElementById('sys-desc');

            if (data.status === 0x0001) {
                sysCard.classList.remove('fault');
                sysIndicator.classList.remove('fault');
                sysTitle.textContent = 'System OK';
                sysDesc.textContent = 'Device is scanning normally';
                document.getElementById('mode-badge').textContent = 'Live';
            } else if (data.status === 0x0000 && data.fps > 25) { // Replay mode
                sysCard.classList.remove('fault');
                sysIndicator.classList.remove('fault');
                sysTitle.textContent = 'Replay Active';
                sysDesc.textContent = 'Streaming captured logs';
                document.getElementById('mode-badge').textContent = 'Replay';
            } else {
                sysCard.classList.add('fault');
                sysIndicator.classList.add('fault');
                sysTitle.textContent = 'Interlock / Fault';
                sysDesc.textContent = 'Status code: 0x' + data.status.toString(16).toUpperCase();
            }

            const pts = parseDist(data.dist);
            lastFrameData = pts;

            // Track history for persistence/trails
            frameHistory.push(pts);
            if (frameHistory.length > maxHistory) {
                frameHistory.shift();
            }

            // Calculate average distance
            let validCount = pts.length;
            document.getElementById('stat-pts').textContent = `${validCount}/${data.dist.length}`;
            
            if (validCount > 0) {
                let sum = 0;
                pts.forEach(p => sum += p.d);
                document.getElementById('stat-avg').textContent = `${Math.round(sum / validCount)}mm`;
            } else {
                document.getElementById('stat-avg').textContent = '0mm';
            }



            draw();
        }

        // Draw coordinate grid, rings, origin and point clouds
        function draw() {
            if (!ctx) return;
            ctx.clearRect(0, 0, canvas.width, canvas.height);

            const cx = canvas.width / 2 + panX;
            const cy = canvas.height / 2 + panY;

            // Draw Range Rings (Concentric circles)
            const ringIntervals = [1000, 2000, 3000, 4000, 5000, 6000, 7000];
            ctx.lineWidth = 1;
            ringIntervals.forEach(r => {
                const radiusPx = r * zoom;
                ctx.strokeStyle = '#1d172a';
                ctx.beginPath();
                ctx.arc(cx, cy, radiusPx, 0, 2 * Math.PI);
                ctx.stroke();

                // Draw ring labels
                ctx.fillStyle = '#4c3e66';
                ctx.font = '10px "Outfit"';
                ctx.fillText(`${r/1000}m`, cx + radiusPx + 4, cy - 3);
            });

            // Draw diagonal grid lines indicating degrees
            ctx.strokeStyle = 'rgba(147, 112, 219, 0.03)';
            for (let deg = -45; deg <= 225; deg += 30) {
                const rad = deg * Math.PI / 180;
                ctx.beginPath();
                ctx.moveTo(cx, cy);
                ctx.lineTo(cx + NO_DETECT_MM * zoom * Math.cos(rad), cy - NO_DETECT_MM * zoom * Math.sin(rad));
                ctx.stroke();
            }

            // Draw boundary lines for 270° arc
            ctx.strokeStyle = 'rgba(147, 112, 219, 0.15)';
            [-45, 225].forEach(deg => {
                const rad = deg * Math.PI / 180;
                ctx.beginPath();
                ctx.moveTo(cx, cy);
                ctx.lineTo(cx + NO_DETECT_MM * zoom * Math.cos(rad), cy - NO_DETECT_MM * zoom * Math.sin(rad));
                ctx.stroke();
            });

            const theme = themes[activeTheme];

            // Render historical trails
            if (renderTrails && frameHistory.length > 1) {
                frameHistory.forEach((oldPts, idx) => {
                    if (idx === frameHistory.length - 1) return; // Skip current frame
                    const alpha = (idx + 1) / (frameHistory.length * 3.5);
                    ctx.fillStyle = theme.accent;
                    ctx.globalAlpha = alpha;
                    
                    oldPts.forEach(p => {
                        ctx.beginPath();
                        ctx.arc(cx + p.x * zoom, cy - p.y * zoom, 2, 0, 2 * Math.PI);
                        ctx.fill();
                    });
                });
                ctx.globalAlpha = 1.0;
            }

            // Render current frame points
            if (lastFrameData) {
                // Draw connecting lines (vector path outline)
                if (renderLines && lastFrameData.length > 1) {
                    ctx.strokeStyle = theme.accent;
                    ctx.lineWidth = 1.5;
                    ctx.globalAlpha = 0.35;
                    ctx.beginPath();
                    ctx.moveTo(cx + lastFrameData[0].x * zoom, cy - lastFrameData[0].y * zoom);
                    for (let i = 1; i < lastFrameData.length; ++i) {
                        ctx.lineTo(cx + lastFrameData[i].x * zoom, cy - lastFrameData[i].y * zoom);
                    }
                    ctx.stroke();
                    ctx.globalAlpha = 1.0;
                }

                // Draw points
                lastFrameData.forEach(p => {
                    ctx.fillStyle = theme.gradient(p.d, NO_DETECT_MM);
                    ctx.beginPath();
                    ctx.arc(cx + p.x * zoom, cy - p.y * zoom, 3, 0, 2 * Math.PI);
                    ctx.fill();
                });
            }

            // Draw scanner origin node
            ctx.shadowBlur = 15;
            ctx.shadowColor = theme.accent;
            ctx.fillStyle = theme.accent;
            ctx.beginPath();
            ctx.arc(cx, cy, 6, 0, 2 * Math.PI);
            ctx.fill();
            ctx.shadowBlur = 0; // Reset shadow
        }

        // Initialize WebSocket connection
        let ws;
        function connect() {
            const wsUri = (window.location.protocol === 'https:' ? 'wss://' : 'ws://') + window.location.host + '/ws';
            ws = new WebSocket(wsUri);

            ws.onopen = () => {
                const statusBadge = document.getElementById('status-badge');
                statusBadge.textContent = 'ONLINE';
                statusBadge.className = 'badge badge-success';
            };

            ws.onclose = () => {
                const statusBadge = document.getElementById('status-badge');
                statusBadge.textContent = 'RECONNECTING...';
                statusBadge.className = 'badge badge-warning';
                setTimeout(connect, 1000);
            };

            ws.onmessage = (event) => {
                try {
                    const data = JSON.parse(event.data);
                    handleFrame(data);
                } catch (e) {
                    console.error("JSON error:", e);
                }
            };
        }

        // Initial setup
        resize();
        panY = canvas.height * 0.15; // Offset slightly down to center view
        zoom = (canvas.height * 0.6) / NO_DETECT_MM;
        draw();
        connect();
    </script>
</body>
</html>
)html";

// ─────────────────────────── Server helpers & WebSocket ──────────────────────

std::string base64_encode(const unsigned char* input, size_t length) {
    static const char lookup[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string result;
    result.reserve((length + 2) / 3 * 4);
    for (size_t i = 0; i < length; i += 3) {
        uint32_t val = (input[i] << 16) | 
                       ((i + 1 < length ? input[i + 1] : 0) << 8) | 
                       (i + 2 < length ? input[i + 2] : 0);
        result.push_back(lookup[(val >> 18) & 0x3F]);
        result.push_back(lookup[(val >> 12) & 0x3F]);
        result.push_back(i + 1 < length ? lookup[(val >> 6) & 0x3F] : '=');
        result.push_back(i + 2 < length ? lookup[val & 0x3F] : '=');
    }
    return result;
}

std::string get_websocket_accept(const std::string& key) {
    std::string magic = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    std::string input = key + magic;
    unsigned char hash[SHA_DIGEST_LENGTH];
    SHA1(reinterpret_cast<const unsigned char*>(input.data()), input.size(), hash);
    return base64_encode(hash, SHA_DIGEST_LENGTH);
}

std::mutex clients_mutex;
std::vector<int> client_fds;

void broadcast_ws_frame(const std::string& text) {
    std::lock_guard<std::mutex> lock(clients_mutex);
    for (auto it = client_fds.begin(); it != client_fds.end(); ) {
        int fd = *it;
        std::string frame;
        frame.push_back(char(0x81)); // FIN bit set, text frame
        size_t len = text.size();
        if (len < 126) {
            frame.push_back(char(len));
        } else if (len < 65536) {
            frame.push_back(char(126));
            frame.push_back(char((len >> 8) & 0xFF));
            frame.push_back(char(len & 0xFF));
        } else {
            frame.push_back(char(127));
            for (int i = 7; i >= 0; --i) {
                frame.push_back(char((len >> (i * 8)) & 0xFF));
            }
        }
        frame.append(text);
        
        ssize_t sent = send(fd, frame.data(), frame.size(), MSG_NOSIGNAL);
        if (sent < 0) {
            close(fd);
            it = client_fds.erase(it);
        } else {
            ++it;
        }
    }
}

void handle_client(int client_fd) {
    char buf[2048];
    ssize_t n = recv(client_fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0) {
        close(client_fd);
        return;
    }
    buf[n] = '\0';
    std::string req(buf);
    
    // Check if WebSocket upgrade request
    if (req.find("Upgrade: websocket") != std::string::npos || 
        req.find("Upgrade: WebSocket") != std::string::npos) {
        
        size_t key_pos = req.find("Sec-WebSocket-Key: ");
        if (key_pos == std::string::npos) {
            close(client_fd);
            return;
        }
        key_pos += 19;
        size_t key_end = req.find("\r\n", key_pos);
        if (key_end == std::string::npos) {
            close(client_fd);
            return;
        }
        std::string ws_key = req.substr(key_pos, key_end - key_pos);
        
        std::string ws_accept = get_websocket_accept(ws_key);
        std::ostringstream response;
        response << "HTTP/1.1 101 Switching Protocols\r\n"
                 << "Upgrade: websocket\r\n"
                 << "Connection: Upgrade\r\n"
                 << "Sec-WebSocket-Accept: " << ws_accept << "\r\n\r\n";
        send(client_fd, response.str().data(), response.str().size(), 0);
        
        {
            std::lock_guard<std::mutex> lock(clients_mutex);
            client_fds.push_back(client_fd);
        }
        
        // Keep reading to detect client disconnection
        while (true) {
            char dummy[128];
            ssize_t r = recv(client_fd, dummy, sizeof(dummy), 0);
            if (r <= 0) break;
        }
        
        {
            std::lock_guard<std::mutex> lock(clients_mutex);
            auto it = std::find(client_fds.begin(), client_fds.end(), client_fd);
            if (it != client_fds.end()) {
                client_fds.erase(it);
            }
        }
        close(client_fd);
    } else {
        // Serve index.html
        std::ostringstream response;
        response << "HTTP/1.1 200 OK\r\n"
                 << "Content-Type: text/html; charset=utf-8\r\n"
                 << "Content-Length: " << strlen(INDEX_HTML) << "\r\n"
                 << "Connection: close\r\n\r\n"
                 << INDEX_HTML;
        send(client_fd, response.str().data(), response.str().size(), 0);
        close(client_fd);
    }
}

void socket_server_thread(int port) {
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        std::cerr << "Failed to create socket\n";
        return;
    }
    
    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    
    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);
    
    if (bind(server_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        std::cerr << "Failed to bind web server to port " << port << "\n";
        close(server_fd);
        return;
    }
    
    if (listen(server_fd, 10) < 0) {
        std::cerr << "Failed to listen\n";
        close(server_fd);
        return;
    }
    
    std::cout << "\n==================================================\n";
    std::cout << "  Keyence SZ-16V Web Server Live Dashboard\n";
    std::cout << "  Open: http://localhost:" << port << " in browser\n";
    std::cout << "==================================================\n\n";
    
    while (true) {
        int client_fd = accept(server_fd, nullptr, nullptr);
        if (client_fd >= 0) {
            std::thread(handle_client, client_fd).detach();
        }
    }
}

// ─────────────────────────── USB / protocol constants ───────────────────────

static constexpr uint16_t VID           = 0x0720;
static constexpr uint16_t PID           = 0x2006;
static constexpr uint8_t  EP_OUT        = 0x02;
static constexpr uint8_t  EP_IN         = 0x81;
static constexpr int      PACKET_SIZE   = 64;
static constexpr int      SCAN_LEN      = 4096;
static constexpr int      DATA_OFFSET   = 16;
static constexpr int      NO_DETECT_MM  = 7500;
static constexpr int      USB_TIMEOUT   = 2000;   // ms

static const uint8_t PKT_HEADER[4] = {0x0e,0x00,0x00,0x00};
static const uint8_t PKT_ACK[4]    = {0x0c,0x00,0x00,0x00};

static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (static_cast<uint16_t>(data[i]) << 8);
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// 64-byte initialization commands
static const uint8_t CMD1[64] = {
    0x70,0x00,0x00,0x00,0x00,0x02,0x00,0x02,0x12,0xfe,0xff,0xff,0xb3,0x43,0x37,0x00,
    0x66,0x00,0x30,0x00,0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,0x61,0x00,0x65,0x00,
    0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD2[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x02,0x10,0xe2,0xcd,0x08,0xb3,0x43,0x37,0x00,
    0x66,0x00,0x30,0x00,0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,0x61,0x00,0x65,0x00,
    0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD3[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0xdf,0x40,0x30,0xaa,0xb3,0x43,0x37,0x00,
    0x66,0x00,0x30,0x00,0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,0x61,0x00,0x65,0x00,
    0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD4[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x08,0x00,0x03,0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,
    0x61,0x00,0x65,0x00,0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,
    0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00,0x33,0x00,0x00,0x33,
    0x80,0x65,0x00,0x00
};
static const uint8_t CMD5[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x02,0x15,0x02,0xcf,0xd3,0xc0,0x00,0xa7,0x08,
    0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,
    0x61,0x00,0x65,0x00,0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,
    0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD6[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x01,0xdf,0x40,0x07,0x9a,0xc0,0x00,0xa7,0x08,
    0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,
    0x61,0x00,0x65,0x00,0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,
    0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};

struct Pkt { const uint8_t* data; int len; };
static const Pkt INIT_SEQ[] = {
    {PKT_HEADER,  4}, {CMD1, 64},
    {PKT_ACK,     4}, {CMD2, 64},
    {PKT_ACK,     4}, {CMD3, 64},
    {PKT_ACK,     4}, {CMD4, 64},
    {PKT_ACK,     4}, {CMD5, 64},
    {PKT_ACK,     4}, {CMD6, 64},
    {PKT_ACK,     4}, {CMD4, 64},
    {PKT_ACK,     4}, {CMD5, 64}
};
static constexpr int INIT_SEQ_LEN = (int)(sizeof(INIT_SEQ)/sizeof(INIT_SEQ[0]));

struct ScanFrame {
    uint16_t seq = 0;
    std::vector<uint16_t> dist;
    uint16_t status_word = 0;
};

class ScanParser {
public:
    ScanParser() = default;

    bool process_packet(const uint8_t* buf, int got, ScanFrame& out_frame) {
        if (got < DATA_OFFSET) return false;

        uint16_t data_len = (static_cast<uint16_t>(buf[8]) << 8) | buf[9];
        uint16_t seq_raw = (static_cast<uint16_t>(buf[12]) << 8) | buf[13];
        bool is_reflectivity = (seq_raw & 0x8000) != 0;

        if (got == 2064 || data_len == 2048) {
            if (is_reflectivity) return false;

            const uint8_t* pld = buf + DATA_OFFSET;
            int num_words = (got - DATA_OFFSET) / 2;

            int sync_word_idx = -1;
            for (int i = 0; i < num_words - 3; ++i) {
                uint16_t w0 = (static_cast<uint16_t>(pld[i*2]) << 8) | pld[i*2+1];
                uint16_t w1 = (static_cast<uint16_t>(pld[i*2+2]) << 8) | pld[i*2+3];
                uint16_t w2 = (static_cast<uint16_t>(pld[i*2+4]) << 8) | pld[i*2+5];
                uint16_t w3 = (static_cast<uint16_t>(pld[i*2+6]) << 8) | pld[i*2+7];
                if (w0 == 0xaaaa && w1 == 0x5555 && w2 == 0xcccc && w3 == 0x3333) {
                    sync_word_idx = i;
                    break;
                }
            }

            int start_word_idx = (sync_word_idx != -1) ? (sync_word_idx + 16) : 112;

            int num_points = 750;
            if (num_words > 27) {
                uint16_t w27 = (static_cast<uint16_t>(pld[27*2]) << 8) | pld[27*2+1];
                if (w27 > 50 && w27 < 2000) {
                    num_points = w27 * 2;
                }
            }

            out_frame.dist.resize(num_points);
            const uint8_t* payload = pld + start_word_idx * 2;
            for (int i = 0; i < num_points; ++i) {
                out_frame.dist[i] = (static_cast<uint16_t>(payload[i*2]) << 8) | payload[i*2+1];
            }
            out_frame.seq = seq_raw;
            out_frame.status_word = 0;
            return true;
        }

        return false;
    }
};

class KeyenceSZ16V {
public:
    KeyenceSZ16V() = default;
    ~KeyenceSZ16V() { disconnect(); }

    bool connect() {
        int r = libusb_init(&ctx_);
        if (r < 0) { err("libusb_init", r); return false; }

        handle_ = libusb_open_device_with_vid_pid(ctx_, VID, PID);
        if (!handle_) {
            fprintf(stderr, "Device 0x%04x:0x%04x not found — is the scanner plugged in?\n",
                    VID, PID);
            libusb_exit(ctx_); ctx_ = nullptr;
            return false;
        }

        if (libusb_kernel_driver_active(handle_, 0) == 1)
            libusb_detach_kernel_driver(handle_, 0);

        r = libusb_set_configuration(handle_, 1);
        if (r < 0 && r != LIBUSB_ERROR_BUSY)
            fprintf(stderr, "Warning: set_configuration: %s\n", libusb_error_name(r));

        r = libusb_claim_interface(handle_, 0);
        if (r < 0) {
            err("claim_interface", r);
            libusb_close(handle_); handle_ = nullptr;
            libusb_exit(ctx_);     ctx_    = nullptr;
            return false;
        }
        return true;
    }

    void disconnect() {
        if (handle_) {
            libusb_release_interface(handle_, 0);
            libusb_close(handle_);
            handle_ = nullptr;
        }
        if (ctx_) { libusb_exit(ctx_); ctx_ = nullptr; }
    }

    bool initialize() {
        // Drain EP_IN
        {
            uint8_t drain[256]; int got = 0;
            while (libusb_bulk_transfer(handle_, EP_IN, drain, sizeof(drain),
                                         &got, 50) == LIBUSB_SUCCESS && got > 0)
                fprintf(stderr, "  (flushed %d stale bytes from EP_IN)\n", got);
        }

        for (int i = 0; i < INIT_SEQ_LEN; ++i) {
            const Pkt& p = INIT_SEQ[i];
            const uint8_t* send_data = p.data;
            int send_len = p.len;
            uint8_t dyn_cmd[PACKET_SIZE] = {0};

            if (i == INIT_SEQ_LEN - 1) {
                // Prime with full scan request (rot=2)
                dyn_cmd[0] = 0x0e;
                dyn_cmd[4] = 0x08; // 2048 bytes
                dyn_cmd[5] = 0x00;
                dyn_cmd[6] = 0x00;
                dyn_cmd[7] = rot_;
                dyn_cmd[8] = 0x00;
                dyn_cmd[9] = 0x00;
                uint16_t crc = crc16_ccitt(dyn_cmd, 10);
                dyn_cmd[10] = static_cast<uint8_t>((crc >> 8) & 0xFF);
                dyn_cmd[11] = static_cast<uint8_t>(crc & 0xFF);
                send_data = dyn_cmd;
                send_len = PACKET_SIZE;
            }

            if (!usb_write(send_data, send_len)) {
                fprintf(stderr, "Init failed at packet %d\n", i);
                return false;
            }
            if (p.len == PACKET_SIZE) {
                uint8_t resp[SCAN_LEN] = {};
                int got = 0, r;
                for (int retry = 0; retry < 8; ++retry) {
                    r = libusb_bulk_transfer(handle_, EP_IN, resp, sizeof(resp), &got, 1000);
                    if (r < 0 || got > 0) break;
                    usleep(10000);
                }
                fprintf(stderr, "  pkt %2d resp: r=%s got=%d  [", i,
                        r < 0 ? libusb_error_name(r) : "OK", got);
                for (int j = 0; j < got && j < 16; ++j) fprintf(stderr, "%02x ", resp[j]);
                fprintf(stderr, "]\n");

                if (i == INIT_SEQ_LEN - 1 && got >= DATA_OFFSET) {
                    rot_ = resp[11];
                }
            }
            usleep(20000);
        }
        return true;
    }

    int read_scan(ScanFrame& frame) {
        if (!usb_write(PKT_ACK, 4)) return -1;

        // Request scan data (2048 bytes)
        uint8_t req[PACKET_SIZE] = {0};
        req[0] = 0x0e;
        req[4] = 0x08; // 2048 bytes
        req[5] = 0x00;
        req[6] = 0x00;
        req[7] = rot_;
        req[8] = 0x00;
        req[9] = 0x00;
        uint16_t crc = crc16_ccitt(req, 10);
        req[10] = static_cast<uint8_t>((crc >> 8) & 0xFF);
        req[11] = static_cast<uint8_t>(crc & 0xFF);

        if (!usb_write(req, PACKET_SIZE)) return -1;

        uint8_t buf[SCAN_LEN];
        int got = 0, r;
        for (int retry = 0; retry < 8; ++retry) {
            r = libusb_bulk_transfer(handle_, EP_IN, buf, SCAN_LEN, &got, USB_TIMEOUT);
            if (r < 0 || got > 0) break;
            usleep(10000);
        }
        if (r < 0) { err("read scan", r); return -1; }
        if (got < 2064) {
            fprintf(stderr, "Short scan response: %d bytes (expected 2064)\n", got);
            return -1;
        }

        uint16_t seq_resp = (static_cast<uint16_t>(buf[12]) << 8) | buf[13];
        uint8_t rot_resp = buf[11];
        rot_ = rot_resp;

        const uint8_t* pld = buf + DATA_OFFSET;
        int num_words = (got - DATA_OFFSET) / 2;

        int sync_word_idx = -1;
        for (int i = 0; i < num_words - 3; ++i) {
            uint16_t w0 = (static_cast<uint16_t>(pld[i*2]) << 8) | pld[i*2+1];
            uint16_t w1 = (static_cast<uint16_t>(pld[i*2+2]) << 8) | pld[i*2+3];
            uint16_t w2 = (static_cast<uint16_t>(pld[i*2+4]) << 8) | pld[i*2+5];
            uint16_t w3 = (static_cast<uint16_t>(pld[i*2+6]) << 8) | pld[i*2+7];
            if (w0 == 0xaaaa && w1 == 0x5555 && w2 == 0xcccc && w3 == 0x3333) {
                sync_word_idx = i;
                break;
            }
        }

        int start_word_idx = (sync_word_idx != -1) ? (sync_word_idx + 16) : 112;

        int num_points = 750;
        if (num_words > 27) {
            uint16_t w27 = (static_cast<uint16_t>(pld[27*2]) << 8) | pld[27*2+1];
            if (w27 > 50 && w27 < 2000) {
                num_points = w27 * 2;
            }
        }

        frame.dist.resize(num_points);
        const uint8_t* payload = pld + start_word_idx * 2;
        for (int i = 0; i < num_points; ++i) {
            frame.dist[i] = (static_cast<uint16_t>(payload[i*2]) << 8) | payload[i*2+1];
        }
        frame.seq = seq_resp;

        // Request status (always rot=2)
        if (!usb_write(PKT_ACK, 4)) return -1;

        uint8_t req_status[PACKET_SIZE] = {0};
        req_status[0] = 0x0e;
        req_status[4] = 0x00;
        req_status[5] = 0x02;
        req_status[6] = 0x00;
        req_status[7] = 0x02;
        req_status[8] = 0x10;
        req_status[9] = 0xe8;
        uint16_t crc_status = crc16_ccitt(req_status, 10);
        req_status[10] = static_cast<uint8_t>((crc_status >> 8) & 0xFF);
        req_status[11] = static_cast<uint8_t>(crc_status & 0xFF);

        if (!usb_write(req_status, PACKET_SIZE)) return -1;

        uint8_t buf_status[64];
        int got_status = 0;
        for (int retry = 0; retry < 8; ++retry) {
            r = libusb_bulk_transfer(handle_, EP_IN, buf_status, sizeof(buf_status), &got_status, USB_TIMEOUT);
            if (r < 0 || got_status > 0) break;
            usleep(10000);
        }
        if (r < 0) { err("read status", r); return -1; }
        if (got_status >= 18) {
            frame.status_word = (static_cast<uint16_t>(buf_status[14]) << 8) | buf_status[15];
        } else {
            frame.status_word = 0;
        }

        return 1;
    }

private:
    bool usb_write(const uint8_t* data, int len) {
        int sent = 0;
        int r = libusb_bulk_transfer(handle_, EP_OUT,
                                     const_cast<uint8_t*>(data), len, &sent, USB_TIMEOUT);
        if (r < 0) {
            fprintf(stderr, "write(%d bytes): %s — clearing halt\n", len, libusb_error_name(r));
            libusb_clear_halt(handle_, EP_OUT);
            usleep(50000);
            sent = 0;
            r = libusb_bulk_transfer(handle_, EP_OUT,
                                     const_cast<uint8_t*>(data), len, &sent, USB_TIMEOUT);
            if (r < 0) { err("write retry", r); return false; }
        }
        if (len % PACKET_SIZE == 0) {
            int z = 0;
            uint8_t zlp[1] = {};
            libusb_bulk_transfer(handle_, EP_OUT, zlp, 0, &z, USB_TIMEOUT);
        }
        return true;
    }
    static void err(const char* op, int r) {
        fprintf(stderr, "%s: %s\n", op, libusb_error_name(r));
    }

    libusb_context*       ctx_    = nullptr;
    libusb_device_handle* handle_ = nullptr;
    uint8_t               rot_    = 2;
};

// ─────────────────────────── PCAP replay ────────────────────────────────────

static std::vector<std::vector<uint8_t>> load_pcap_scans(const std::string& path) {
    std::vector<std::vector<uint8_t>> frames;
    std::ifstream f(path, std::ios::binary);
    if (!f) { fprintf(stderr, "Cannot open: %s\n", path.c_str()); return frames; }

    uint8_t gh[24];
    if (!f.read(reinterpret_cast<char*>(gh), 24)) return frames;
    uint32_t magic, linktype;
    std::memcpy(&magic,    gh,      4);
    std::memcpy(&linktype, gh + 20, 4);
    if (magic != 0xa1b2c3d4u || linktype != 249) {
        fprintf(stderr, "Not a USBPcap file\n");
        return frames;
    }

    while (f) {
        uint8_t rec[16];
        if (!f.read(reinterpret_cast<char*>(rec), 16)) break;
        uint32_t incl_len;
        std::memcpy(&incl_len, rec + 8, 4);
        std::vector<uint8_t> pkt(incl_len);
        if (!f.read(reinterpret_cast<char*>(pkt.data()), incl_len)) break;

        if (incl_len < 27) continue;
        uint16_t hdr_len;  std::memcpy(&hdr_len, pkt.data(), 2);
        if (hdr_len != 27) continue;
        uint8_t  endpoint = pkt[21];
        uint8_t  xfer     = pkt[22];
        uint32_t data_len; std::memcpy(&data_len, pkt.data() + 23, 4);

        if (endpoint == EP_IN && xfer == 3 && (data_len == 2064 || data_len == 1518))
            frames.emplace_back(pkt.begin() + hdr_len, pkt.begin() + hdr_len + data_len);
    }
    return frames;
}

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }

int main(int argc, char** argv) {
    std::signal(SIGINT,  on_signal);
    std::signal(SIGTERM, on_signal);

    bool text_only = false;
    std::string replay_path;
    int port = 8080;

    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--text")   text_only = true;
        if (std::string(argv[i]) == "--replay" && i+1 < argc) replay_path = argv[++i];
        if (std::string(argv[i]) == "--port"   && i+1 < argc) port        = std::stoi(argv[++i]);
    }

    // Start background HTTP/WebSocket server
    std::thread(socket_server_thread, port).detach();

    // ── Replay mode ──────────────────────────────────────────────────────────
    if (!replay_path.empty()) {
        auto pcap_frames = load_pcap_scans(replay_path);
        if (pcap_frames.empty()) {
            fprintf(stderr, "No scan frames found in %s\n", replay_path.c_str());
            return 1;
        }
        printf("Loaded %zu scan frames from %s — streaming (replay loops)\n",
               pcap_frames.size(), replay_path.c_str());

        ScanParser parser;
        ScanFrame frame;
        auto t_prev = std::chrono::steady_clock::now();
        double fps = 0.0;
        int frame_n = 0;
        size_t fi = 0;

        while (!g_stop) {
            const auto& buf = pcap_frames[fi % pcap_frames.size()];
            ++fi;

            if (parser.process_packet(buf.data(), buf.size(), frame)) {
                ++frame_n;

                auto now = std::chrono::steady_clock::now();
                double dt = std::chrono::duration<double>(now - t_prev).count();
                fps = 0.9 * fps + 0.1 / std::max(dt, 1e-6);
                t_prev = now;

                // Broadcast WS JSON frame
                std::ostringstream json;
                json << "{\"seq\":" << frame.seq 
                     << ",\"status\":" << frame.status_word 
                     << ",\"fps\":" << fps
                     << ",\"dist\":[";
                for (size_t k = 0; k < frame.dist.size(); ++k) {
                    json << frame.dist[k];
                    if (k + 1 < frame.dist.size()) json << ",";
                }
                json << "]}";
                broadcast_ws_frame(json.str());

                if (text_only) {
                    printf("frame %4d  seq=0x%04x  status=0x%04x  pts=%zu  %.1f fps\n",
                           frame_n, frame.seq, frame.status_word, frame.dist.size(), fps);
                    fflush(stdout);
                } else {
                    if (frame_n % 10 == 0) {
                        printf("[Replay] frame %d | seq=0x%04x | clients=%zu | %.1f fps\n",
                               frame_n, frame.seq, client_fds.size(), fps);
                        fflush(stdout);
                    }
                }
                usleep(56000); // Throttles replay loop to ~18 fps
            }
        }
        return 0;
    }

    // ── Live mode ────────────────────────────────────────────────────────────
    KeyenceSZ16V scanner;

    std::cout << "Connecting to Keyence SZ-16V (0x0720:0x2006)...\n";
    if (!scanner.connect()) return 1;
    std::cout << "Connected. Initializing...\n";
    if (!scanner.initialize()) { scanner.disconnect(); return 1; }
    std::cout << "Ready. Streaming scan data.\n";

    ScanFrame frame;
    auto t_prev = std::chrono::steady_clock::now();
    double fps = 0.0;
    int frame_n = 0;

    while (!g_stop) {
        int res = scanner.read_scan(frame);
        if (res < 0) break;
        if (res == 0) {
            usleep(5000);
            continue;
        }
        ++frame_n;

        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - t_prev).count();
        fps = 0.9 * fps + 0.1 / std::max(dt, 1e-6);
        t_prev = now;

        // Broadcast WS JSON frame
        std::ostringstream json;
        json << "{\"seq\":" << frame.seq 
             << ",\"status\":" << frame.status_word 
             << ",\"fps\":" << fps
             << ",\"dist\":[";
        for (size_t i = 0; i < frame.dist.size(); ++i) {
            json << frame.dist[i];
            if (i + 1 < frame.dist.size()) json << ",";
        }
        json << "]}";
        broadcast_ws_frame(json.str());

        if (text_only) {
            printf("frame %4d  seq=0x%04x  status=0x%04x  pts=%zu  %.1f fps\n",
                   frame_n, frame.seq, frame.status_word, frame.dist.size(), fps);
            fflush(stdout);
        } else {
            if (frame_n % 10 == 0) {
                printf("[Live] frame %d | seq=0x%04x | status=0x%04x | clients=%zu | %.1f fps\n",
                       frame_n, frame.seq, frame.status_word, client_fds.size(), fps);
                fflush(stdout);
            }
        }
    }

    std::cout << "\nStopped after " << frame_n << " frames.\n";
    scanner.disconnect();
    return 0;
}
