/**
 * app.js – Frontend Controller cho Dashboard Giam Sat Kho & Robot AGV (v7.0)
 * Dap ung day du cac yeu cau:
 * Trang 1:
 *  - Map chuan RViz 2D (Dark theme, Costmap Inflation, Luoi 1m, Quy dao A-Star va MPC chuyen dong)
 *  - Ke hang hien thi tung o: Khong co hang = MAU DEN | Co hang = MAU THEO KE
 * Trang 2:
 *  - Giao dien dep, chuyen nghiep, hien thi truc quan ma tran 3 cot cua ke hang
 *  - Trung tam ra lenh Nhap / Xuat kho dieu phoi robot di chuyen tu dong den tung ke
 */

// ── BIẾN TOÀN CỤC & TRẠNG THÁI HỆ THỐNG ───────────────────────────────────────
let ws = null;
let pollTimer = null;

let robotState = {
  connected: false,
  x: 0.0,
  y: 0.0,
  yaw: 0.0,
  enabled: true,
  estopped: false,
  speed: 0.0,
  battery: 100,
  nav_status: "Sẵn sàng",
  arm_status: "IDLE",
  attached_box: "",
  arm_joints: [0.000, -1.8918, 1.9647, 0.48, -0.48],
};

let robotTargetPose = { x: 0.0, y: 0.0, yaw: 0.0 };
let robotRenderPose = { x: 0.0, y: 0.0, yaw: 0.0 };
let robotRenderPoseInitialized = false;

function normalizeAngle(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

let liveBoxesList = [];
let selectedBoxId = null;
let lastBoxesSig = "";

let mapMeta = {
  resolution: 0.03,
  origin: [-0.763, -0.987, 0.0],
  width: 232,
  height: 98,
  map_name: "map_kho_that.yaml",
  is_real_map: true,
  map_profile: "real",
  map_profile_label: "Map Phần Cứng",
};
let mapResetToastTimer = null;

let landmarksUserToggled = false;
let mapLayout = null;

const DEFAULT_SIM_LAYOUT = {
  home: { x: 0.0, y: 0.0, yaw: 0.0, size_m: 0.46, label: "⚡ HOME (Tag 45)" },
  shelves: [
    { key: "ke_in", name: "KỆ IN", center: [3.00, -0.46], width_m: 0.48, depth_m: 0.22, is_vertical: false, label_side: "top", theme_color: "#22c55e", tiers: 2, cols: 2, tag_ids: [0, 1] },
    { key: "ke_1", name: "KỆ LƯU KHO", center: [4.37, -0.46], width_m: 0.48, depth_m: 0.22, is_vertical: false, label_side: "top", theme_color: "#2563eb", tiers: 2, cols: 2, tag_ids: [3, 4] },
    { key: "ke_out_1", name: "KỆ OUT 1", center: [2.05, 1.24], width_m: 0.28, depth_m: 0.22, is_vertical: false, label_side: "bottom", theme_color: "#f97316", tiers: 1, cols: 1, tag_ids: [12] },
    { key: "ke_out_2", name: "KỆ OUT 2", center: [5.56, 0.86], width_m: 0.22, depth_m: 0.28, is_vertical: true, label_side: "left", theme_color: "#f97316", tiers: 1, cols: 1, tag_ids: [15] },
  ],
};

let currentMission = {
  active: false,
  action: "inbound",
  rack: "ke_in",
  tier: 1,
  col: 2,
  tag_id: 1,
  step: 0,
  step_name: "Chờ nhiệm vụ mới",
  progress: 0,
  status_text: "Robot đang sẵn sàng tại trạm HOME (0.00, 0.00).",
};

let racksInData = {};
let racksOutData = {};
let warehouseAlerts = [];
let warehouseCounts = {};
let currentRackTab = "ke_in";
let activeOrderMode = "inbound"; // "inbound" | "outbound" | "manual"
let manualEditTool = "toggle"; // "toggle" (thêm/gỡ 1 click) | "move" (chuyển giữa 2 ô)
let manualMoveSrc = null; // { rack, tier, col, item }
let manualEditBusy = false;
let manualLastMessage = "";
let orderSelection = {
  inbound: { src: null, dst: null },
  outbound: { src: null, dst: null },
};
let lastServerOrderError = "";

// Dữ liệu cảm biến & quỹ đạo hiển thị trên Canvas
let scanPoints = [];
let pathPoints = [];
let astarPoints = [];
let localPlanPoints = [];
let trailPoints = [];
let currentGoal = null;

function clearAllMapPaths() {
  trailPoints = [];
  pathPoints = [];
  astarPoints = [];
  localPlanPoints = [];
  currentGoal = null;
}

// Cấu hình bật/tắt lớp hiển thị RViz2
const rvizLayers = {
  costmap: true,
  scan: true,
  path: true,
  landmarks: true,
};

// Biến điều khiển Canvas (Pan & Zoom) & RViz Live Map / Costmap
let mapCanvas = null;
let ctx = null;
let mapImage = new Image();
let mapLoaded = false;
let liveMapImage = new Image();
let liveMapLoaded = false;
let liveMapMeta = { version: 0, width: 304, height: 192, resolution: 0.025, origin_x: -4.2, origin_y: -2.4 };
let costmapImage = new Image();
let costmapLoaded = false;
let costmapMeta = { version: 0, width: 0, height: 0, resolution: 0.05, origin_x: -4.0, origin_y: -2.5 };

let viewTransform = { scale: 1.0, panX: 0, panY: 0, rotDeg: 0, centerX: 0, centerY: 0, pivotX: 0, pivotY: 0 };
let isDragging = false;
let dragStart = { x: 0, y: 0 };
let hasMoved = false;
let renderDirty = true;
let animFrameId = null;

// Cache chống vẽ lại DOM lặp vô ích gây giật
let lastInMatrixSig = "";
let lastOutStationsSig = "";

// ── KHỞI CHẠY ỨNG DỤNG ────────────────────────────────────────────────────────
document.addEventListener("DOMContentLoaded", () => {
  initCanvas();
  initWebSocket();
  startPolling();
  startLiveCameraLoop();
  updateInboundPreview();
  updateOutboundPreview();
  updateSelectedSlotHint();
  loadDestTagDirectory();
  startAnimationLoop();
});

// ── LUỒNG CAMERA TRỰC TIẾP CHỐNG ĐEN MÀN HÌNH (DOUBLE-BUFFERED 10 FPS) ───────
let _camLoopStarted = false;
let _camInFlight = false;
let _camTimerId = null;

function _fetchNextCameraFrame() {
  if (_camInFlight) return;
  const imgEl = document.getElementById("camera-stream");
  if (!imgEl) return;
  if (document.hidden) {
    _camTimerId = setTimeout(_fetchNextCameraFrame, 500);
    return;
  }
  _camInFlight = true;
  const loader = new Image();
  const url = `/api/vision/dock/live.jpg?t=${Date.now()}`;
  const finish = (ok) => {
    _camInFlight = false;
    if (ok && loader.naturalWidth > 0) {
      imgEl.src = url;
    }
    _camTimerId = setTimeout(_fetchNextCameraFrame, ok ? 100 : 650);
  };
  loader.onload = () => finish(true);
  loader.onerror = () => finish(false);
  loader.src = url;
}

function startLiveCameraLoop() {
  if (_camLoopStarted) {
    if (_camTimerId) {
      clearTimeout(_camTimerId);
      _camTimerId = null;
    }
    _camInFlight = false;
    _fetchNextCameraFrame();
    return;
  }
  _camLoopStarted = true;
  _fetchNextCameraFrame();
}

function requestRender() {
  renderDirty = true;
}

function startAnimationLoop() {
  let lastTs = performance.now();
  let lastPoseUiTs = 0;
  function loop(ts) {
    const dt = Math.min(Math.max((ts - lastTs) / 1000.0, 0.001), 0.1);
    lastTs = ts;

    // Nội suy trực tiếp 60 FPS từ robotRenderPose tới robotTargetPose mượt mà không vọt lố
    const dx = robotTargetPose.x - robotRenderPose.x;
    const dy = robotTargetPose.y - robotRenderPose.y;
    const dist = Math.hypot(dx, dy);
    const dYaw = normalizeAngle(robotTargetPose.yaw - robotRenderPose.yaw);

    let isMoving = false;
    if (!robotRenderPoseInitialized || dist > 1.2) {
      robotRenderPose.x = robotTargetPose.x;
      robotRenderPose.y = robotTargetPose.y;
      robotRenderPose.yaw = robotTargetPose.yaw;
      robotRenderPoseInitialized = true;
    } else {
      const factor = 1.0 - Math.exp(-25.0 * dt);
      if (dist > 0.0005) {
        robotRenderPose.x += dx * factor;
        robotRenderPose.y += dy * factor;
        isMoving = true;
      } else {
        robotRenderPose.x = robotTargetPose.x;
        robotRenderPose.y = robotTargetPose.y;
      }

      if (Math.abs(dYaw) > 0.001) {
        robotRenderPose.yaw = normalizeAngle(robotRenderPose.yaw + dYaw * factor);
        isMoving = true;
      } else {
        robotRenderPose.yaw = robotTargetPose.yaw;
      }
    }

    // Luôn đồng bộ robotState cho UI hiển thị tọa độ theo thời gian thực
    robotState.x = robotRenderPose.x;
    robotState.y = robotRenderPose.y;
    robotState.yaw = robotRenderPose.yaw;
    if (isMoving && ts - lastPoseUiTs >= 60) {
      lastPoseUiTs = ts;
      updateRobotPoseUI();
    }

    const hasPathPulse = pathPoints.length > 0 || astarPoints.length > 0;
    if (renderDirty || isMoving || hasPathPulse) {
      renderDirty = false;
      renderMap();
    }
    animFrameId = requestAnimationFrame(loop);
  }
  animFrameId = requestAnimationFrame(loop);
}

function toggleRvizLayer(layerName, btnEl) {
  rvizLayers[layerName] = !rvizLayers[layerName];
  if (layerName === "landmarks") {
    landmarksUserToggled = true;
  }
  if (btnEl) {
    btnEl.classList.toggle("active", rvizLayers[layerName]);
  }
  requestRender();
}

function applyMapMetadata(meta, refit = true) {
  if (!meta) return;
  const newW = Number(meta.width) || mapMeta.width;
  const newH = Number(meta.height) || mapMeta.height;
  const newRes = Number(meta.resolution) || mapMeta.resolution;
  let newOx = mapMeta.origin[0];
  let newOy = mapMeta.origin[1];
  if (Array.isArray(meta.origin) && meta.origin.length >= 2) {
    newOx = Number(meta.origin[0]);
    newOy = Number(meta.origin[1]);
  } else {
    if (meta.origin_x !== undefined) newOx = Number(meta.origin_x);
    if (meta.origin_y !== undefined) newOy = Number(meta.origin_y);
  }

  const changed = (
    newW !== mapMeta.width
    || newH !== mapMeta.height
    || Math.abs(newRes - mapMeta.resolution) > 1e-6
    || Math.abs(newOx - mapMeta.origin[0]) > 1e-4
    || Math.abs(newOy - mapMeta.origin[1]) > 1e-4
  );

  mapMeta.width = newW;
  mapMeta.height = newH;
  mapMeta.resolution = newRes;
  mapMeta.origin = [newOx, newOy, 0.0];
  if (meta.map_name) mapMeta.map_name = meta.map_name;
  if (meta.is_real_map !== undefined) mapMeta.is_real_map = Boolean(meta.is_real_map);
  if (meta.map_profile) mapMeta.map_profile = meta.map_profile;
  if (meta.map_profile_label) mapMeta.map_profile_label = meta.map_profile_label;
  if (meta.layout && Array.isArray(meta.layout.shelves)) {
    mapLayout = meta.layout;
  }
  if (meta.real_shelves && Object.keys(meta.real_shelves).length > 0) {
    realShelvesCatalog = meta.real_shelves;
    if (typeof updateRealPickCoordsUI === "function") {
      updateRealPickCoordsUI();
    }
  }

  if (mapMeta.is_real_map) {
    const hasCustomLayout = Boolean(mapLayout && Array.isArray(mapLayout.shelves) && mapLayout.shelves.length > 0);
    if (!landmarksUserToggled) {
      rvizLayers.landmarks = hasCustomLayout;
      const lmBtn = document.getElementById("btn-layer-landmarks");
      if (lmBtn) lmBtn.classList.toggle("active", rvizLayers.landmarks);
    }
    if (!robotRenderPoseInitialized) {
      const hx = mapLayout?.home?.x ?? 0.0;
      const hy = mapLayout?.home?.y ?? 0.0;
      const hyaw = mapLayout?.home?.yaw ?? 0.0;
      robotTargetPose = { x: hx, y: hy, yaw: hyaw };
      robotRenderPose = { x: hx, y: hy, yaw: hyaw };
    }
  }

  const titleEl = document.getElementById("map-card-title");
  if (titleEl && mapMeta.is_real_map) {
    const isRoom = String(mapMeta.map_name || "").includes("phong_rieng");
    const isSim = String(mapMeta.map_profile || "").startsWith("sim");
    titleEl.textContent = `Bản đồ · ${isRoom ? "Phòng Riêng" : "Phòng Lab"}${isSim ? " (Sim)" : ""}`;
  }
  syncMapProfileUI(mapMeta.map_profile || "real_lab");

  if (mapMeta.is_real_map && !window._realRacksDropdownSynced) {
    window._realRacksDropdownSynced = true;
    renderWarehouseOverviewBoard();
  }

  if ((changed || !window._mapInitialFitted) && refit) {
    window._mapInitialFitted = true;
    fitMapToCanvas();
  }
  requestRender();
}

// ── 0. ĐIỀU HƯỚNG TABS (MỤC 1 & MỤC 2) ─────────────────────────────────────────
function switchMainTab(tabId) {
  if (document.body.classList.contains("ui-xloc")) return;
  document.querySelectorAll(".tab-page").forEach((el) => el.classList.remove("active"));
  document.querySelectorAll(".nav-tab-btn").forEach((el) => el.classList.remove("active"));

  const page = document.getElementById(tabId);
  if (page) page.classList.add("active");

  if (tabId === "tab-control") {
    const btn = document.getElementById("btn-tab-control");
    if (btn) btn.classList.add("active");
    setTimeout(() => {
      resizeCanvas();
      fitMapToCanvas();
      renderMap();
    }, 60);
  } else if (tabId === "tab-inventory") {
    const btn = document.getElementById("btn-tab-inventory");
    if (btn) btn.classList.add("active");
    renderWarehouseOverviewBoard();
  }
}

// ── 1. KHỞI TẠO BẢN ĐỒ CANVAS (RVIZ 2D STYLE) ─────────────────────────────────
function initCanvas() {
  mapCanvas = document.getElementById("mapCanvas");
  if (!mapCanvas) return;
  ctx = mapCanvas.getContext("2d");

  resizeCanvas();
  window.addEventListener("resize", () => {
    resizeCanvas();
    fitMapToCanvas();
    renderMap();
  });

  // Nạp metadata bản đồ trước (hỗ trợ cả map_kho_that.yaml và warehouse_map.yaml)
  fetch("/api/map")
    .then((r) => (r.ok ? r.json() : null))
    .then((meta) => {
      if (meta) {
        applyMapMetadata(meta, true);
      }
    })
    .catch(() => {});

  // Nạp hình ảnh bản đồ tĩnh + live RViz map + global costmap
  mapImage.src = "/api/map/image?v=" + Date.now();
  mapImage.onload = () => {
    mapLoaded = true;
    fitMapToCanvas();
    requestRender();
  };
  mapImage.onerror = () => {
    mapLoaded = false;
    fitMapToCanvas();
    requestRender();
  };

  fetch("/api/map/live/meta")
    .then((r) => (r.ok ? r.json() : null))
    .then((meta) => {
      if (meta) {
        applyMapMetadata(meta, true);
        if (meta.version > 0) refreshLiveMapImage(meta);
      }
    })
    .catch(() => {});

  fetch("/api/map/costmap/meta")
    .then((r) => (r.ok ? r.json() : null))
    .then((meta) => {
      if (meta && meta.version > 0) refreshCostmapImage(meta);
    })
    .catch(() => {});

  const container = document.getElementById("canvas-container");
  if (!container) return;

  container.addEventListener("mousedown", (e) => {
    isDragging = true;
    hasMoved = false;
    dragStart.x = e.clientX - viewTransform.panX;
    dragStart.y = e.clientY - viewTransform.panY;
  });

  window.addEventListener("mousemove", (e) => {
    if (!isDragging) return;
    hasMoved = true;
    viewTransform.panX = e.clientX - dragStart.x;
    viewTransform.panY = e.clientY - dragStart.y;
    renderMap();
  });

  window.addEventListener("mouseup", (e) => {
    if (isDragging) {
      isDragging = false;
      if (!hasMoved && e.target === mapCanvas) {
        const rect = mapCanvas.getBoundingClientRect();
        handleCanvasClick(e.clientX - rect.left, e.clientY - rect.top);
      }
    }
  });

  container.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      const zoomFactor = e.deltaY < 0 ? 1.15 : 0.85;
      zoomMap(zoomFactor);
    },
    { passive: false }
  );
}

function resizeCanvas() {
  const container = document.getElementById("canvas-container");
  if (!container || !mapCanvas) return;
  mapCanvas.width = container.clientWidth;
  mapCanvas.height = container.clientHeight;
}

function fitMapToCanvas() {
  if (!mapCanvas) return;
  const cw = mapCanvas.width;
  const ch = mapCanvas.height;
  const mw = mapMeta.width || 304;
  const mh = mapMeta.height || 192;
  const res = mapMeta.resolution || 0.03;

  // Tự động zoom sát vùng hoạt động thực tế (HOME + các kệ + tường bao quanh) để bản đồ tràn viền, không thừa khoảng trống!
  const layout = mapLayout || DEFAULT_SIM_LAYOUT;
  let minPx = Infinity, maxPx = -Infinity, minPy = Infinity, maxPy = -Infinity;
  const expandWorld = (wx, wy, halfW = 0.0, halfH = 0.0) => {
    const p1 = worldToMapPixel(wx - halfW, wy - halfH);
    const p2 = worldToMapPixel(wx + halfW, wy + halfH);
    minPx = Math.min(minPx, p1.x, p2.x);
    maxPx = Math.max(maxPx, p1.x, p2.x);
    minPy = Math.min(minPy, p1.y, p2.y);
    maxPy = Math.max(maxPy, p1.y, p2.y);
  };

  if (layout && Array.isArray(layout.shelves) && layout.shelves.length > 0) {
    if (layout.home) {
      const hs = (layout.home.size_m || 0.50) * 0.5;
      expandWorld(layout.home.x ?? 0.0, layout.home.y ?? 0.0, hs, hs);
    }
    for (const s of layout.shelves) {
      if (Array.isArray(s.center) && s.center.length >= 2) {
        expandWorld(Number(s.center[0]), Number(s.center[1]), (Number(s.width_m) || 0.3) * 0.5, (Number(s.depth_m) || 0.2) * 0.5);
      }
    }
  }

  let roiX0 = 0, roiY0 = 0, roiW = mw, roiH = mh;
  if (Number.isFinite(minPx) && Number.isFinite(maxPx) && maxPx > minPx && maxPy > minPy) {
    const padX = 0.45 / res;
    const padY = 0.35 / res;
    roiX0 = Math.max(0, minPx - padX);
    const roiX1 = Math.min(mw, maxPx + padX);
    roiY0 = Math.max(0, minPy - padY);
    const roiY1 = Math.min(mh, maxPy + padY);
    roiW = Math.max(20, roiX1 - roiX0);
    roiH = Math.max(20, roiY1 - roiY0);
  }

  // Tính vùng trống an toàn ở giữa bản đồ (tránh bị 2 bảng nổi trái/phải và thanh trạng thái trên che khuất!)
  let padLeft = 0, padRight = 0, padTop = 0, padBottom = 0;
  if (document.body.classList.contains("ui-xloc") && cw > 920) {
    const leftDock = document.querySelector(".xloc-dock-left");
    const rightDock = document.querySelector(".xloc-dock-right");
    const topBar = document.querySelector(".xloc-top-status");
    const botBar = document.querySelector(".xloc-bottom-bar");
    padLeft = leftDock ? leftDock.offsetWidth + 24 : 320;
    padRight = rightDock ? rightDock.offsetWidth + 24 : 304;
    padTop = topBar ? topBar.offsetHeight + 24 : 112;
    padBottom = botBar ? botBar.offsetHeight + 24 : 62;
  }
  const availW = Math.max(200, cw - padLeft - padRight);
  const availH = Math.max(180, ch - padTop - padBottom);

  // Tính khung bao thực tế sau khi xoay góc viewTransform.rotDeg để phòng luôn vừa khít tâm giữa
  const rotRad = ((viewTransform.rotDeg || 0) * Math.PI) / 180;
  const cR = Math.abs(Math.cos(rotRad));
  const sR = Math.abs(Math.sin(rotRad));
  const rotRoiW = Math.max(20, roiW * cR + roiH * sR);
  const rotRoiH = Math.max(20, roiW * sR + roiH * cR);

  const scale = Math.min(availW / rotRoiW, availH / rotRoiH) * 0.94;
  viewTransform.scale = scale;
  viewTransform.pivotX = padLeft + availW / 2;
  viewTransform.pivotY = padTop + availH / 2;
  viewTransform.centerX = roiX0 + roiW / 2;
  viewTransform.centerY = roiY0 + roiH / 2;
  viewTransform.panX = 0;
  viewTransform.panY = 0;
}

function getDefaultMapRotation(profileId) {
  if (mapLayout && Number.isFinite(Number(mapLayout.default_rotation_deg))) {
    return Number(mapLayout.default_rotation_deg);
  }
  const prof = _normalizeProfileKey(profileId || mapMeta?.map_profile || "real_lab");
  const isRoom = prof === "real_room" || prof === "sim_room" || String(mapMeta?.map_name || "").includes("phong_rieng");
  return isRoom ? -80 : 0;
}

function _mapRotationStorageKey(profileId) {
  const prof = _normalizeProfileKey(profileId || mapMeta?.map_profile || "real_lab");
  return `agv_map_rot_deg_v2_${prof}`;
}

function setMapRotation(degVal, persist = true) {
  let deg = Number(degVal);
  if (!Number.isFinite(deg)) deg = 0;
  deg = Math.max(-180, Math.min(180, Math.round(deg)));
  viewTransform.rotDeg = deg;
  const sl = document.getElementById("map-rotate-slider");
  const vl = document.getElementById("map-rotate-val");
  if (sl && Number(sl.value) !== deg) sl.value = String(deg);
  if (vl) vl.textContent = `${deg}°`;
  if (persist) {
    try { localStorage.setItem(_mapRotationStorageKey(), String(deg)); } catch (_) {}
  }
  renderMap();
}

function resetMapRotationToDefault() {
  const defDeg = getDefaultMapRotation();
  setMapRotation(defDeg, true);
  fitMapToCanvas();
  renderMap();
}

function loadSavedMapRotation(profileId) {
  try {
    const raw = localStorage.getItem(_mapRotationStorageKey(profileId));
    if (raw !== null && raw !== "") {
      const saved = Number(raw);
      if (Number.isFinite(saved)) {
        setMapRotation(saved, false);
        return;
      }
    }
  } catch (_) {}
  setMapRotation(getDefaultMapRotation(profileId), false);
}

function isDarkThemeActive() {
  return document.body.classList.contains("theme-dark");
}

function applyUiTheme(themeName, persist = true) {
  const dark = themeName === "dark";
  document.body.classList.toggle("theme-dark", dark);
  const btn = document.getElementById("btn-theme-toggle");
  if (btn) {
    btn.textContent = dark ? "☀ Sáng" : "☾ Tối";
    btn.title = dark ? "Chuyển sang chế độ Sáng" : "Chuyển sang chế độ Tối";
  }
  if (persist) {
    try { localStorage.setItem("agv_ui_theme", dark ? "dark" : "light"); } catch (_) {}
  }
  // Xóa cache bản đồ beautified để dựng lại đúng bảng màu sáng/tối ngay
  _beautifiedMapCache = { key: "", canvas: null };
  renderMap();
}

function toggleUiTheme() {
  applyUiTheme(isDarkThemeActive() ? "light" : "dark", true);
}

let _beautifiedMapCache = { key: "", canvas: null };

function _dilateBinaryMask(mask, w, h) {
  const out = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) {
    const y0 = y > 0 ? y - 1 : 0;
    const y1 = y < h - 1 ? y + 1 : h - 1;
    for (let x = 0; x < w; x++) {
      const x0 = x > 0 ? x - 1 : 0;
      const x1 = x < w - 1 ? x + 1 : w - 1;
      let hit = 0;
      for (let ny = y0; ny <= y1 && !hit; ny++) {
        const row = ny * w;
        for (let nx = x0; nx <= x1; nx++) {
          if (mask[row + nx]) {
            hit = 1;
            break;
          }
        }
      }
      out[y * w + x] = hit;
    }
  }
  return out;
}

function _upsampleBilinear(src, w, h, up) {
  const ow = w * up;
  const oh = h * up;
  const out = new Float32Array(ow * oh);
  const x0Arr = new Int32Array(ow);
  const x1Arr = new Int32Array(ow);
  const dxArr = new Float32Array(ow);
  const maxX = w - 1.0001;
  const maxY = h - 1.0001;

  for (let ox = 0; ox < ow; ox++) {
    let sx = (ox + 0.5) / up - 0.5;
    if (sx < 0) sx = 0;
    else if (sx > maxX) sx = maxX;
    const x0 = sx | 0;
    x0Arr[ox] = x0;
    x1Arr[ox] = x0 + 1 < w ? x0 + 1 : w - 1;
    dxArr[ox] = sx - x0;
  }

  for (let oy = 0; oy < oh; oy++) {
    let sy = (oy + 0.5) / up - 0.5;
    if (sy < 0) sy = 0;
    else if (sy > maxY) sy = maxY;
    const y0 = sy | 0;
    const y1 = y0 + 1 < h ? y0 + 1 : h - 1;
    const dy = sy - y0;
    const invDy = 1.0 - dy;
    const r0 = y0 * w;
    const r1 = y1 * w;
    const outRow = oy * ow;
    for (let ox = 0; ox < ow; ox++) {
      const x0 = x0Arr[ox];
      const x1 = x1Arr[ox];
      const dx = dxArr[ox];
      const invDx = 1.0 - dx;
      out[outRow + ox] =
        (src[r0 + x0] * invDx + src[r0 + x1] * dx) * invDy +
        (src[r1 + x0] * invDx + src[r1 + x1] * dx) * dy;
    }
  }
  return out;
}

function _boxBlurSeparable(src, w, h, r) {
  if (r <= 0) return new Float32Array(src);
  const invK = 1.0 / (2 * r + 1);
  const tmp = new Float32Array(w * h);
  const out = new Float32Array(w * h);

  // Quét ngang
  for (let y = 0; y < h; y++) {
    const row = y * w;
    let acc = 0;
    for (let dx = -r; dx <= r; dx++) {
      const cx = dx < 0 ? 0 : (dx >= w ? w - 1 : dx);
      acc += src[row + cx];
    }
    tmp[row] = acc * invK;
    for (let x = 1; x < w; x++) {
      const rem = x - r - 1;
      const add = x + r;
      acc += src[row + (add >= w ? w - 1 : add)] - src[row + (rem < 0 ? 0 : rem)];
      tmp[row + x] = acc * invK;
    }
  }

  // Quét dọc
  for (let x = 0; x < w; x++) {
    let acc = 0;
    for (let dy = -r; dy <= r; dy++) {
      const cy = dy < 0 ? 0 : (dy >= h ? h - 1 : dy);
      acc += tmp[cy * w + x];
    }
    out[x] = acc * invK;
    for (let y = 1; y < h; y++) {
      const rem = y - r - 1;
      const add = y + r;
      acc += tmp[(add >= h ? h - 1 : add) * w + x] - tmp[(rem < 0 ? 0 : rem) * w + x];
      out[y * w + x] = acc * invK;
    }
  }
  return out;
}

function getBeautifiedMapCanvas(img, isDark) {
  if (!img || !img.naturalWidth || !img.naturalHeight) return null;
  const srcW = img.naturalWidth;
  const srcH = img.naturalHeight;
  const cacheKey = `xloc2|${img.src}|${srcW}x${srcH}|${isDark ? "D" : "L"}`;
  if (_beautifiedMapCache.key === cacheKey && _beautifiedMapCache.canvas) {
    return _beautifiedMapCache.canvas;
  }

  try {
    // 1. Đọc pixel bản đồ gốc PGM/PNG (0 = tường, 128/205 = vùng ngoài, 254/255 = sàn kho)
    const rawC = document.createElement("canvas");
    rawC.width = srcW;
    rawC.height = srcH;
    const rawCtx = rawC.getContext("2d", { willReadFrequently: true });
    rawCtx.drawImage(img, 0, 0);
    const imgData = rawCtx.getImageData(0, 0, srcW, srcH).data;

    const total = srcW * srcH;
    let free = new Uint8Array(total);
    const wall = new Uint8Array(total);
    for (let i = 0; i < total; i++) {
      const lum = imgData[i * 4];
      const alp = imgData[i * 4 + 3];
      if (alp < 30) continue;
      if (lum < 85) wall[i] = 1;
      else if (lum > 225) free[i] = 1;
    }

    // 2. Vá lỗ kim nhỏ (1-2px) bên trong sàn kho để bề mặt liền mạch kiểu XLOC
    for (let pass = 0; pass < 2; pass++) {
      const nextFree = new Uint8Array(free);
      for (let y = 1; y < srcH - 1; y++) {
        const rPrev = (y - 1) * srcW;
        const rCur = y * srcW;
        const rNext = (y + 1) * srcW;
        for (let x = 1; x < srcW - 1; x++) {
          const idx = rCur + x;
          if (free[idx] || wall[idx]) continue;
          const nb =
            free[rPrev + x - 1] + free[rPrev + x] + free[rPrev + x + 1] +
            free[rCur + x - 1] + free[rCur + x + 1] +
            free[rNext + x - 1] + free[rNext + x] + free[rNext + x + 1];
          if (nb >= 5) nextFree[idx] = 1;
        }
      }
      free = nextFree;
    }

    // 3. Chỉ giữ tường thuộc khung phòng (cách vùng sàn <= 2 ô), loại sạch đốm nhiễu rời ngoài phòng
    const nearFree2 = _dilateBinaryMask(_dilateBinaryMask(free, srcW, srcH), srcW, srcH);
    const cleanWall = new Float32Array(total);
    const freeF = new Float32Array(total);
    const roomF = new Float32Array(total);
    for (let y = 0; y < srcH; y++) {
      const y0 = y > 0 ? y - 1 : 0;
      const y1 = y < srcH - 1 ? y + 1 : srcH - 1;
      for (let x = 0; x < srcW; x++) {
        const idx = y * srcW + x;
        const isF = free[idx];
        freeF[idx] = isF;
        let isW = 0;
        if (wall[idx] && nearFree2[idx]) {
          const x0 = x > 0 ? x - 1 : 0;
          const x1 = x < srcW - 1 ? x + 1 : srcW - 1;
          let nbW = 0;
          for (let ny = y0; ny <= y1; ny++) {
            const r = ny * srcW;
            for (let nx = x0; nx <= x1; nx++) {
              if (nx === x && ny === y) continue;
              if (wall[r + nx]) nbW++;
            }
          }
          if (nbW >= 1) isW = 1;
        }
        cleanWall[idx] = isW;
        roomF[idx] = isF || isW ? 1.0 : 0.0;
      }
    }

    // 4. Nâng độ phân giải 4× (map nhỏ/vừa) + làm mịn đường viền kiến trúc kiểu XLOC
    const maxDim = Math.max(srcW, srcH);
    const up = maxDim <= 320 ? 4 : (maxDim <= 640 ? 2 : 1);
    const ow = srcW * up;
    const oh = srcH * up;
    const blurFloor = up >= 4 ? 1 : (up >= 2 ? 1 : 0);
    const blurShadow = up >= 4 ? 4 : (up >= 2 ? 2 : 1);

    const fUp = _upsampleBilinear(freeF, srcW, srcH, up);
    const fField = blurFloor > 0
      ? _boxBlurSeparable(_boxBlurSeparable(fUp, ow, oh, blurFloor), ow, oh, blurFloor)
      : fUp;
    const wField = blurFloor > 0
      ? _boxBlurSeparable(_upsampleBilinear(cleanWall, srcW, srcH, up), ow, oh, blurFloor)
      : _upsampleBilinear(cleanWall, srcW, srcH, up);
    const rmUp = _upsampleBilinear(roomF, srcW, srcH, up);
    const rmField = _boxBlurSeparable(_boxBlurSeparable(rmUp, ow, oh, blurShadow), ow, oh, blurShadow);

    // 5. Tổng hợp 4 lớp chuẩn XLOC:
    //    (a) Bóng đổ nổi mềm quanh khung phòng | (b) Sàn phẳng trắng/tối
    //    (c) Độ dày tường xám đá nhạt | (d) Viền mực mảnh sắc nét ở mép trong tường
    const outC = document.createElement("canvas");
    outC.width = ow;
    outC.height = oh;
    const octx = outC.getContext("2d");
    const outImg = octx.createImageData(ow, oh);
    const px = outImg.data;

    const shR = isDark ? 2 : 100, shG = isDark ? 6 : 116, shB = isDark ? 23 : 139, shAlpha = isDark ? 0.60 : 0.24;
    const flR = isDark ? 22 : 255, flG = isDark ? 33 : 255, flB = isDark ? 53 : 255;
    const wbR = isDark ? 51 : 176, wbG = isDark ? 65 : 189, wbB = isDark ? 85 : 206, wbAlpha = isDark ? 0.80 : 0.65;
    const opR = isDark ? 71 : 148, opG = isDark ? 85 : 163, opB = isDark ? 105 : 184, opAlpha = isDark ? 0.45 : 0.50;
    const thR = isDark ? 148 : 51, thG = isDark ? 163 : 65, thB = isDark ? 184 : 85, thAlpha = 0.65;
    const inR = isDark ? 226 : 15, inG = isDark ? 232 : 23, inB = isDark ? 240 : 42, inAlpha = 0.98;
    const gradGain = up >= 4 ? 4.2 : (up >= 2 ? 2.6 : 1.7);
    const openGain = up >= 4 ? 2.6 : (up >= 2 ? 1.8 : 1.2);

    const clamp01 = (v) => (v <= 0 ? 0 : (v >= 1 ? 1 : v));

    for (let y = 0; y < oh; y++) {
      const row = y * ow;
      const yPrev = y > 0 ? (y - 1) * ow : row;
      const yNext = y < oh - 1 ? (y + 1) * ow : row;
      for (let x = 0; x < ow; x++) {
        const idx = row + x;
        const fv = fField[idx];
        const wv = wField[idx];
        const rv = rmField[idx];

        // Bỏ qua nhanh vùng nền hoàn toàn trống ngoài phòng
        if (rv < 0.08 && fv < 0.02 && wv < 0.02) continue;

        let cr = 0, cg = 0, cb = 0, ca = 0;
        const over = (sr, sg, sb, sa) => {
          if (sa <= 0.001) return;
          const inv = 1.0 - sa;
          const na = sa + ca * inv;
          if (na > 1e-5) {
            const invNa = 1.0 / na;
            cr = (sr * sa + cr * ca * inv) * invNa;
            cg = (sg * sa + cg * ca * inv) * invNa;
            cb = (sb * sa + cb * ca * inv) * invNa;
            ca = na;
          }
        };

        // Lớp 1: Bóng đổ nổi mềm ngoài viền phòng kiểu XLOC
        const shM = clamp01((rv - 0.08) / 0.55) * (1.0 - clamp01((fv - 0.42) / 0.12));
        over(shR, shG, shB, shM * shAlpha);

        // Lớp 2: Sàn phòng sắc nét khử răng cưa
        const flM = clamp01((fv - 0.44) / 0.09);
        over(flR, flG, flB, flM);

        // Lớp 3: Độ dày tường màu xám đá kiến trúc (thay cục đen dày)
        const wbM = clamp01((wv - 0.34) / 0.16) * (1.0 - clamp01((fv - 0.54) / 0.10));
        over(wbR, wbG, wbB, wbM * wbAlpha);

        // Lớp 4: Viền mực mảnh sắc nét dọc mép trong tường kiểu XLOC
        const xPrev = x > 0 ? x - 1 : 0;
        const xNext = x < ow - 1 ? x + 1 : ow - 1;
        const gx = (fField[row + xNext] - fField[row + xPrev]) * 0.5;
        const gy = (fField[yNext + x] - fField[yPrev + x]) * 0.5;
        const gradF = Math.hypot(gx, gy);

        const hasWall = clamp01((wv - 0.08) / 0.22);
        const inkOpen = clamp01(gradF * openGain - 0.15) * (1.0 - hasWall);
        const inkThin = clamp01((wv - 0.55) / 0.25) * clamp01((0.72 - fv) / 0.35) * 0.38;
        const inkWall = clamp01(gradF * gradGain - 0.12) * hasWall;

        over(opR, opG, opB, inkOpen * opAlpha);
        over(thR, thG, thB, inkThin * thAlpha);
        over(inR, inG, inB, inkWall * inAlpha);

        const p4 = idx * 4;
        px[p4] = cr + 0.5;
        px[p4 + 1] = cg + 0.5;
        px[p4 + 2] = cb + 0.5;
        px[p4 + 3] = ca * 255 + 0.5;
      }
    }

    octx.putImageData(outImg, 0, 0);
    _beautifiedMapCache = { key: cacheKey, canvas: outC };
    return outC;
  } catch (err) {
    console.warn("Không beautify được bản đồ:", err);
    return null;
  }
}

function updateMapScaleBar() {
  const lineEl = document.getElementById("xloc-scale-line");
  const txtEl = document.getElementById("xloc-scale-text");
  const metaEl = document.getElementById("xloc-scale-meta");
  if (!lineEl || !txtEl) return;

  const res = mapMeta.resolution || 0.03;
  const pxPerMeter = (viewTransform.scale || 1) / res;
  // Chọn mốc thước đẹp (0.2m, 0.5m, 1m, 2m, 5m) sao cho độ rộng thước nằm trong 55..135 px
  const candidates = [0.2, 0.5, 1.0, 2.0, 5.0];
  let bestM = 1.0;
  for (const m of candidates) {
    const px = m * pxPerMeter;
    bestM = m;
    if (px >= 56 && px <= 140) break;
  }
  const barPx = Math.max(36, Math.min(160, Math.round(bestM * pxPerMeter)));
  lineEl.style.width = `${barPx}px`;
  txtEl.textContent = bestM >= 1 ? `${bestM} m` : `${Math.round(bestM * 100)} cm`;

  if (metaEl) {
    const isRoom = String(mapMeta.map_name || "").includes("phong_rieng");
    const cmPx = Math.round(res * 1000) / 10;
    metaEl.textContent = `${isRoom ? "Phòng Riêng" : "Phòng Lab"} · ${cmPx} cm/px`;
  }
}

function drawRoundedRectPath(c, x, y, w, h, r) {
  const rad = Math.max(0, Math.min(r, Math.abs(w) / 2, Math.abs(h) / 2));
  c.beginPath();
  c.moveTo(x + rad, y);
  c.lineTo(x + w - rad, y);
  c.quadraticCurveTo(x + w, y, x + w, y + rad);
  c.lineTo(x + w, y + h - rad);
  c.quadraticCurveTo(x + w, y + h, x + w - rad, y + h);
  c.lineTo(x + rad, y + h);
  c.quadraticCurveTo(x, y + h, x, y + h - rad);
  c.lineTo(x, y + rad);
  c.quadraticCurveTo(x, y, x + rad, y);
  c.closePath();
}

function drawOrderPreviewArrow() {
  if (activeOrderMode === "manual") return;
  const sel = orderSelection[activeOrderMode];
  if (!sel || !sel.src || !sel.dst) return;
  const layout = mapLayout || DEFAULT_SIM_LAYOUT;
  const shelves = Array.isArray(layout?.shelves) ? layout.shelves : [];
  const srcS = shelves.find((s) => s.key === sel.src.rack);
  const dstS = shelves.find((s) => s.key === sel.dst.rack);
  if (!srcS?.center || !dstS?.center) return;

  const p1 = worldToMapPixel(srcS.center[0], srcS.center[1]);
  const p2 = worldToMapPixel(dstS.center[0], dstS.center[1]);
  const dx = p2.x - p1.x;
  const dy = p2.y - p1.y;
  const dist = Math.hypot(dx, dy);
  if (dist < 4) return;

  const isDark = isDarkThemeActive();
  const col = activeOrderMode === "inbound"
    ? (isDark ? "rgba(52, 211, 153, 0.85)" : "rgba(22, 163, 74, 0.82)")
    : (isDark ? "rgba(251, 146, 60, 0.88)" : "rgba(234, 88, 12, 0.85)");

  ctx.save();
  ctx.strokeStyle = col;
  ctx.fillStyle = col;
  ctx.lineWidth = 2.2 / viewTransform.scale;
  ctx.setLineDash([6 / viewTransform.scale, 5 / viewTransform.scale]);
  ctx.beginPath();
  ctx.moveTo(p1.x, p1.y);
  ctx.lineTo(p2.x, p2.y);
  ctx.stroke();

  // Đầu mũi tên ở phía kệ đích
  const ang = Math.atan2(dy, dx);
  const headLen = 9 / viewTransform.scale;
  const tipX = p2.x - Math.cos(ang) * (10 / viewTransform.scale);
  const tipY = p2.y - Math.sin(ang) * (10 / viewTransform.scale);
  ctx.setLineDash([]);
  ctx.beginPath();
  ctx.moveTo(tipX, tipY);
  ctx.lineTo(tipX - headLen * Math.cos(ang - 0.45), tipY - headLen * Math.sin(ang - 0.45));
  ctx.lineTo(tipX - headLen * Math.cos(ang + 0.45), tipY - headLen * Math.sin(ang + 0.45));
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function toggleFloatCard(cardId) {
  const el = document.getElementById(cardId);
  if (!el) return;
  el.classList.toggle("collapsed");
}

function toggleMapFullscreen() {
  const card = document.querySelector(".map-card");
  const btn = document.getElementById("btn-map-fullscreen");
  if (!card) return;
  const isFull = card.classList.toggle("map-fullscreen");
  document.body.classList.toggle("map-fullscreen-open", isFull);
  if (btn) {
    btn.textContent = isFull ? "✕" : "⛶";
    btn.title = isFull ? "Thu nhỏ (ESC)" : "Phóng to toàn màn hình";
  }
  requestAnimationFrame(() => {
    resizeCanvas();
    fitMapToCanvas();
    renderMap();
  });
}

document.addEventListener("keydown", (e) => {
  if (e.key === "Escape") {
    const card = document.querySelector(".map-card.map-fullscreen");
    if (card) toggleMapFullscreen();
  }
});

function zoomMap(factor) {
  if (!mapCanvas) return;
  viewTransform.panX *= factor;
  viewTransform.panY *= factor;
  viewTransform.scale *= factor;
  renderMap();
}

function resetMapView() {
  fitMapToCanvas();
  renderMap();
}

const MAP_PROFILE_LABELS = {
  real_lab: { short: "Thực • Phòng Lab", full: "Thực Tế • Map Phòng Lab" },
  real_room: { short: "Thực • Phòng Riêng", full: "Thực Tế • Map Phòng Riêng" },
  sim_lab: { short: "Mô phỏng • Lab", full: "Mô Phỏng • Map Phòng Lab" },
  sim_room: { short: "Mô phỏng • Phòng Riêng", full: "Mô Phỏng • Map Phòng Riêng" },
};

function _normalizeProfileKey(profileId) {
  const raw = String(profileId || "").trim().toLowerCase();
  if (raw === "real" || raw === "real_lab") return "real_lab";
  if (raw === "real_room" || raw === "room") return "real_room";
  if (raw === "sim" || raw === "sim_lab") return "sim_lab";
  if (raw === "sim_room") return "sim_room";
  return "real_lab";
}

function syncMapProfileUI(profileId) {
  const prof = _normalizeProfileKey(profileId);
  const isSim = prof.startsWith("sim");
  const info = MAP_PROFILE_LABELS[prof] || MAP_PROFILE_LABELS.real_lab;
  const pill = document.getElementById("active-map-pill");
  if (pill) {
    pill.textContent = info.short;
    pill.classList.toggle("sim", isSim);
    pill.classList.toggle("real", !isSim);
  }
  for (const key of ["real_lab", "real_room", "sim_lab", "sim_room"]) {
    const opt = document.getElementById(`opt-map-${key}`);
    const badge = document.getElementById(`badge-map-${key}`);
    if (opt) opt.classList.toggle("active", prof === key);
    if (badge) badge.textContent = prof === key ? "Đang dùng" : "";
  }
  const rpSelect = document.getElementById("rp-map-profile-select");
  if (rpSelect && rpSelect.value !== prof) {
    rpSelect.value = prof;
  }
  if (window._lastRotProfileSynced !== prof) {
    window._lastRotProfileSynced = prof;
    loadSavedMapRotation(prof);
  }

  const legendEl = document.getElementById("map-legend-bar");
  if (legendEl) {
    legendEl.innerHTML =
      '<span><i class="legend-dot home"></i>HOME</span>' +
      '<span><i class="legend-dot in"></i>Kệ IN</span>' +
      '<span><i class="legend-dot storage" style="background:#3b82f6;"></i>Lưu kho</span>' +
      '<span><i class="legend-dot out"></i>Kệ OUT</span>' +
      '<span><i class="legend-dot empty"></i>Trống</span>' +
      '<span><i class="legend-dot costmap"></i>Costmap</span>' +
      '<span><i class="legend-dot path"></i>Đường đi</span>';
  }
}

function showMapResetToast(text, isError = false) {
  const toast = document.getElementById("map-reset-toast");
  if (!toast) return;
  toast.textContent = text;
  toast.classList.toggle("error", Boolean(isError));
  toast.classList.add("show");
  if (mapResetToastTimer) clearTimeout(mapResetToastTimer);
  mapResetToastTimer = setTimeout(() => {
    toast.classList.remove("show");
  }, 3600);
}

function toggleResetMapMenu(ev) {
  if (ev) ev.stopPropagation();
  closeResetBoxesMenus();
  const dd = document.getElementById("map-reset-dropdown");
  if (!dd) return;
  dd.classList.toggle("open");
}

function closeResetMapMenu() {
  const dd = document.getElementById("map-reset-dropdown");
  if (dd) dd.classList.remove("open");
}

function toggleResetBoxesMenu(ev, ddId) {
  if (ev) ev.stopPropagation();
  closeResetMapMenu();
  const target = document.getElementById(ddId);
  for (const id of ["box-reset-dropdown-map", "box-reset-dropdown-inv"]) {
    if (id !== ddId) {
      const other = document.getElementById(id);
      if (other) other.classList.remove("open");
    }
  }
  if (target) target.classList.toggle("open");
}

function closeResetBoxesMenus() {
  for (const id of ["box-reset-dropdown-map", "box-reset-dropdown-inv"]) {
    const el = document.getElementById(id);
    if (el) el.classList.remove("open");
  }
}

async function resetBoxesInventory(preset = "default") {
  closeResetBoxesMenus();
  const btns = [
    document.getElementById("btn-reset-boxes-map"),
    document.getElementById("btn-reset-boxes-inv"),
  ].filter(Boolean);
  btns.forEach((b) => b.classList.add("loading"));

  const fbEl = document.getElementById("wh-route-feedback");
  try {
    const res = await fetch("/api/boxes/reset", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ preset }),
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok || !data.success) {
      const errMsg = data?.detail || data?.message || `HTTP ${res.status}`;
      if (fbEl) {
        fbEl.className = "wh-route-feedback err";
        fbEl.textContent = `❌ ${errMsg}`;
      }
      if (typeof showMapResetToast === "function") {
        showMapResetToast(`❌ ${errMsg}`, true);
      }
      return;
    }

    // Xóa lựa chọn ô cũ trên Mục 2 & cập nhật ngay sơ đồ kệ + bản đồ 2D
    orderSelection.inbound = { src: null, dst: null };
    orderSelection.outbound = { src: null, dst: null };
    manualMoveSrc = null;
    lastServerOrderError = "";
    const okMsg = data.message || "✅ Đã reset hàng hóa thành công.";
    if (activeOrderMode === "manual") manualLastMessage = okMsg;
    if (Array.isArray(data.boxes)) {
      liveBoxesList = data.boxes;
      lastBoxesSig = "";
      renderBoxesGrid(liveBoxesList);
    }
    if (data.racks_in) {
      racksInData = data.racks_in;
      renderInRacksMatrix(data.racks_in, data.counts?.in_stock, data.counts?.in_capacity);
    }
    if (data.racks_out) {
      racksOutData = data.racks_out;
      renderOutStations(data.racks_out, data.counts?.out_stock, data.counts?.out_capacity);
    }
    if (Array.isArray(data.alerts)) warehouseAlerts = data.alerts;
    if (data.counts) warehouseCounts = data.counts;
    renderWarehouseOverviewBoard();
    requestRender();

    if (fbEl) {
      fbEl.className = "wh-route-feedback ok";
      fbEl.textContent = okMsg;
    }
    if (typeof showMapResetToast === "function") {
      showMapResetToast(okMsg, false);
    }
  } catch (err) {
    const errTxt = `❌ Lỗi mạng khi reset hàng: ${err?.message || err}`;
    if (fbEl) {
      fbEl.className = "wh-route-feedback err";
      fbEl.textContent = errTxt;
    }
    if (typeof showMapResetToast === "function") {
      showMapResetToast(errTxt, true);
    }
  } finally {
    btns.forEach((b) => b.classList.remove("loading"));
  }
}

document.addEventListener("click", (e) => {
  const dd = document.getElementById("map-reset-dropdown");
  if (dd && !dd.contains(e.target)) {
    dd.classList.remove("open");
  }
  for (const id of ["box-reset-dropdown-map", "box-reset-dropdown-inv"]) {
    const bdd = document.getElementById(id);
    if (bdd && !bdd.contains(e.target)) {
      bdd.classList.remove("open");
    }
  }
});

function applyMapResetClientState(payload) {
  const meta = payload?.meta || payload;
  const prof = _normalizeProfileKey(payload?.profile || meta?.map_profile || mapMeta.map_profile || "real_lab");

  // Xóa sạch đường đi, vệt cũ, tia LiDAR cũ, hộp cũ, live map & costmap cache để vẽ mới 100%
  trailPoints = [];
  pathPoints = [];
  astarPoints = [];
  localPlanPoints = [];
  scanPoints = [];
  currentGoal = null;
  liveMapLoaded = false;
  liveMapMeta.version = 0;
  costmapLoaded = false;
  costmapMeta.version = 0;
  liveBoxesList = Array.isArray(payload?.boxes) ? payload.boxes : [];
  selectedBoxId = liveBoxesList.length > 0 ? liveBoxesList[0].aruco_id : null;
  lastBoxesSig = "";
  renderBoxesGrid(liveBoxesList);
  if (typeof loadDestTagDirectory === "function") {
    loadDestTagDirectory();
  }

  if (payload?.real_shelves && Object.keys(payload.real_shelves).length > 0) {
    realShelvesCatalog = payload.real_shelves;
  } else if (meta?.real_shelves && Object.keys(meta.real_shelves).length > 0) {
    realShelvesCatalog = meta.real_shelves;
  }

  if (meta) {
    meta.map_profile = prof;
    applyMapMetadata(meta, true);
  } else {
    syncMapProfileUI(prof);
  }
  if (typeof updateRealPickCoordsUI === "function") {
    updateRealPickCoordsUI();
  }

  const hx = mapLayout?.home?.x ?? 0.0;
  const hy = mapLayout?.home?.y ?? 0.0;
  const hyaw = mapLayout?.home?.yaw ?? 0.0;
  robotTargetPose = { x: hx, y: hy, yaw: hyaw };
  robotRenderPose = { x: hx, y: hy, yaw: hyaw };
  robotRenderPoseInitialized = true;
  updateRobotPoseUI();

  const imgUrl = (meta && meta.image_url) ? meta.image_url : ("/api/map/image?v=" + Date.now());
  mapImage.src = imgUrl + (imgUrl.includes("?") ? "&t=" : "?t=") + Date.now();
  fitMapToCanvas();
  requestRender();
}

async function resetMapProfile(mapType) {
  closeResetMapMenu();
  const prof = _normalizeProfileKey(mapType);
  const btn = document.getElementById("btn-reset-map");
  const label = (MAP_PROFILE_LABELS[prof] || MAP_PROFILE_LABELS.real_lab).full;
  if (btn) btn.classList.add("loading");
  showMapResetToast(`⏳ Đang chuyển sang ${label}...`);

  try {
    const res = await fetch("/api/map/reset", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        map_type: prof,
        reset_pose: true,
        clear_costmap: true,
      }),
    });
    const d = await res.json();
    if (!res.ok || !d.success) {
      throw new Error(d.detail || d.message || "Không thể chuyển bản đồ");
    }
    applyMapResetClientState(d);
    showMapResetToast(d.message || `✅ Đã chuyển sang ${label}`);
    fetchSummary();
  } catch (err) {
    showMapResetToast(`⚠️ Lỗi chuyển ${label}: ${err.message}`, true);
  } finally {
    if (btn) btn.classList.remove("loading");
  }
}

// Chuyển đổi tọa độ thế giới (m) <-> Tọa độ Pixel Bản đồ
function worldToMapPixel(wx, wy) {
  const res = mapMeta.resolution || 0.025;
  const ox = mapMeta.origin[0];
  const oy = mapMeta.origin[1];
  const h = mapMeta.height || 192;

  const px = (wx - ox) / res;
  const py = h - (wy - oy) / res;
  return { x: px, y: py };
}

function mapPixelToWorld(px, py) {
  const res = mapMeta.resolution || 0.025;
  const ox = mapMeta.origin[0];
  const oy = mapMeta.origin[1];
  const h = mapMeta.height || 192;

  const wx = ox + px * res;
  const wy = oy + (h - py) * res;
  return { x: wx, y: wy };
}

async function handleCanvasClick(screenX, screenY) {
  const pivX = viewTransform.pivotX || (mapCanvas ? mapCanvas.width / 2 : 0);
  const pivY = viewTransform.pivotY || (mapCanvas ? mapCanvas.height / 2 : 0);
  const dxS = screenX - (pivX + viewTransform.panX);
  const dyS = screenY - (pivY + viewTransform.panY);
  const invRad = -((viewTransform.rotDeg || 0) * Math.PI) / 180;
  const rx = dxS * Math.cos(invRad) - dyS * Math.sin(invRad);
  const ry = dxS * Math.sin(invRad) + dyS * Math.cos(invRad);
  const mapPx = rx / (viewTransform.scale || 1) + viewTransform.centerX;
  const mapPy = ry / (viewTransform.scale || 1) + viewTransform.centerY;

  const world = mapPixelToWorld(mapPx, mapPy);
  const dx = world.x - robotState.x;
  const dy = world.y - robotState.y;
  const goalYaw = Math.hypot(dx, dy) > 0.15 ? Math.atan2(dy, dx) : robotState.yaw;

  currentGoal = { x: world.x, y: world.y };
  renderMap();

  try {
    const res = await fetch("/api/robot/goal", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ x: world.x, y: world.y, yaw: goalYaw }),
    });
    const d = await res.json();
    if (d.success) {
      console.log(`Đã gửi Goal Pose tới x=${world.x.toFixed(2)}, y=${world.y.toFixed(2)}, yaw=${goalYaw.toFixed(2)}`);
    }
  } catch (err) {
    console.error("Lỗi gửi goal:", err);
  }
}

// ── 2. VẼ BẢN ĐỒ CHUẨN RVIZ 2D ─────────────────────────────────────────────────
function refreshLiveMapImage(meta) {
  if (!meta) return;
  liveMapMeta = Object.assign({}, liveMapMeta, meta);
  applyMapMetadata(meta, true);
  const img = new Image();
  img.onload = () => {
    liveMapImage = img;
    liveMapLoaded = true;
    requestRender();
  };
  img.src = `/api/map/live.png?v=${meta.version || 0}&t=${Date.now()}`;
}

function refreshCostmapImage(meta) {
  if (!meta) return;
  costmapMeta = Object.assign({}, costmapMeta, meta);
  const img = new Image();
  img.onload = () => {
    costmapImage = img;
    costmapLoaded = true;
    requestRender();
  };
  img.src = `/api/map/costmap.png?v=${meta.version || 0}&t=${Date.now()}`;
}

function drawGridImageWorldAligned(img, meta, alpha = 1.0, smooth = false) {
  if (!img || !meta || !meta.width || !meta.height) return;
  const res = meta.resolution || 0.025;
  const ox = meta.origin_x !== undefined ? meta.origin_x : (meta.origin ? meta.origin[0] : -4.2);
  const oy = meta.origin_y !== undefined ? meta.origin_y : (meta.origin ? meta.origin[1] : -2.4);
  const worldW = meta.width * res;
  const worldH = meta.height * res;
  const tl = worldToMapPixel(ox, oy + worldH);
  const br = worldToMapPixel(ox + worldW, oy);
  ctx.save();
  ctx.globalAlpha = alpha;
  ctx.imageSmoothingEnabled = Boolean(smooth);
  ctx.drawImage(img, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
  ctx.restore();
}

function drawPathPolyline(points, color, widthPx, dashed = false, animateDash = false) {
  if (!points || points.length < 2) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = widthPx / viewTransform.scale;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  if (dashed) {
    ctx.setLineDash([7 / viewTransform.scale, 5 / viewTransform.scale]);
    if (animateDash) {
      ctx.lineDashOffset = -(Date.now() / 45) % 100;
    }
  }
  ctx.beginPath();
  for (let i = 0; i < points.length; i++) {
    const p = worldToMapPixel(points[i][0], points[i][1]);
    if (i === 0) ctx.moveTo(p.x, p.y);
    else ctx.lineTo(p.x, p.y);
  }
  ctx.stroke();
  ctx.restore();
}

function renderMap() {
  if (!ctx || !mapCanvas) return;

  const isXloc = document.body.classList.contains("ui-xloc");
  const isDark = isDarkThemeActive();
  // Nền bản đồ Sáng (XLOC blueprint) hoặc Tối (Engineering midnight)
  ctx.fillStyle = isXloc ? (isDark ? "#0b1220" : "#dce3ec") : "#1b2230";
  ctx.fillRect(0, 0, mapCanvas.width, mapCanvas.height);

  if (isXloc) {
    // Vẽ lưới kỹ thuật toàn màn hình nền
    const res = mapMeta.resolution || 0.03;
    const stepPx = Math.max(18, (0.5 / res) * (viewTransform.scale || 1));
    ctx.save();
    ctx.strokeStyle = isDark ? "rgba(148, 163, 184, 0.10)" : "rgba(148, 163, 184, 0.28)";
    ctx.lineWidth = 1;
    const offX = ((viewTransform.panX % stepPx) + stepPx) % stepPx;
    const offY = ((viewTransform.panY % stepPx) + stepPx) % stepPx;
    for (let gx = offX; gx < mapCanvas.width; gx += stepPx) {
      ctx.beginPath();
      ctx.moveTo(gx, 0);
      ctx.lineTo(gx, mapCanvas.height);
      ctx.stroke();
    }
    for (let gy = offY; gy < mapCanvas.height; gy += stepPx) {
      ctx.beginPath();
      ctx.moveTo(0, gy);
      ctx.lineTo(mapCanvas.width, gy);
      ctx.stroke();
    }
    ctx.restore();
  }

  const pivX = viewTransform.pivotX || (mapCanvas.width / 2);
  const pivY = viewTransform.pivotY || (mapCanvas.height / 2);
  const rotRad = ((viewTransform.rotDeg || 0) * Math.PI) / 180;

  ctx.save();
  ctx.translate(pivX + viewTransform.panX, pivY + viewTransform.panY);
  if (rotRad !== 0) ctx.rotate(rotRad);
  ctx.scale(viewTransform.scale, viewTransform.scale);
  ctx.translate(-viewTransform.centerX, -viewTransform.centerY);

  const mw = mapMeta.width || 304;
  const mh = mapMeta.height || 192;

  // 1. Bản đồ kiến trúc CAD đã lọc nhiễu & làm mịn tường (vùng ngoài trong suốt)
  drawRvizWarehouseStructure(mw, mh);

  // 2. Lớp Global Costmap dịu mắt (alpha 0.36 tránh che khuất tường & kệ)
  if (rvizLayers.costmap && costmapLoaded && costmapMeta.width > 0) {
    drawGridImageWorldAligned(costmapImage, costmapMeta, isDark ? 0.42 : 0.34);
  }

  // 3. Các kệ hàng bo tròn 2.5D & hộp ArUco + mũi tên xem trước khi chọn cặp ô
  if (rvizLayers.landmarks) {
    drawWarehouseLandmarks();
    drawArucoBoxes();
    drawOrderPreviewArrow();
  }

  // 4. Đường đi quy hoạch mượt kiểu XLOC (có viền trắng/tối nổi bật)
  if (rvizLayers.path) {
    const casingColor = isDark ? "rgba(15, 23, 42, 0.85)" : "rgba(255, 255, 255, 0.9)";
    const mainPathColor = isDark ? "#38bdf8" : "#4f46e5";
    const globalPathColor = isDark ? "#34d399" : "#2563eb";
    if (astarPoints.length > 1) {
      drawPathPolyline(astarPoints, casingColor, 4.4, false, false);
      drawPathPolyline(astarPoints, mainPathColor, 2.4, false, false);
    }
    if (pathPoints.length > 1) {
      drawPathPolyline(pathPoints, casingColor, 5.0, false, false);
      drawPathPolyline(pathPoints, globalPathColor, 2.8, false, false);
    }
    drawPathPolyline(localPlanPoints, "#f59e0b", 2.0, false, false);

    const activePath = pathPoints.length > 1 ? pathPoints : astarPoints;
    if (activePath && activePath.length > 1) {
      const lastPt = activePath[activePath.length - 1];
      const gp = worldToMapPixel(lastPt[0], lastPt[1]);
      const pulseR = (7 + Math.sin(Date.now() / 220) * 2.0) / viewTransform.scale;
      ctx.strokeStyle = globalPathColor;
      ctx.lineWidth = 2 / viewTransform.scale;
      ctx.beginPath();
      ctx.arc(gp.x, gp.y, pulseR, 0, Math.PI * 2);
      ctx.stroke();
    }
  }

  // 5. Đám mây điểm LiDAR (/scan) dạng chấm tròn đỏ san hô gọn gàng
  if (rvizLayers.scan && scanPoints.length > 0) {
    ctx.fillStyle = isDark ? "rgba(248, 113, 113, 0.9)" : "rgba(239, 68, 68, 0.85)";
    const rDot = Math.max(1.8 / viewTransform.scale, 0.75);
    for (let i = 0; i < scanPoints.length; i++) {
      const p = worldToMapPixel(scanPoints[i][0], scanPoints[i][1]);
      ctx.beginPath();
      ctx.arc(p.x, p.y, rDot, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  // 6. Đích đến Goal Pose thủ công
  if (currentGoal) {
    const gp = worldToMapPixel(currentGoal.x, currentGoal.y);
    ctx.strokeStyle = "#f59e0b";
    ctx.fillStyle = "rgba(245, 158, 11, 0.28)";
    ctx.lineWidth = 2 / viewTransform.scale;
    ctx.beginPath();
    ctx.arc(gp.x, gp.y, 7 / viewTransform.scale, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }

  // 7. Trục tọa độ gốc Map nhỏ tinh tế (X=Đỏ, Y=Xanh lá)
  const originP = worldToMapPixel(0, 0);
  const axisLen = 0.20 / (mapMeta.resolution || 0.025);
  ctx.lineWidth = 1.4 / viewTransform.scale;
  ctx.strokeStyle = "rgba(239, 68, 68, 0.75)";
  ctx.beginPath();
  ctx.moveTo(originP.x, originP.y);
  ctx.lineTo(originP.x + axisLen, originP.y);
  ctx.stroke();
  ctx.strokeStyle = "rgba(34, 197, 94, 0.75)";
  ctx.beginPath();
  ctx.moveTo(originP.x, originP.y);
  ctx.lineTo(originP.x, originP.y - axisLen);
  ctx.stroke();

  // 8. Robot AGV
  drawRobot();

  ctx.restore();
  updateMapScaleBar();
}

// Vẽ cấu trúc phòng (đã lọc nhiễu + làm mịn CAD + vùng ngoài trong suốt)
function drawRvizWarehouseStructure(mw, mh) {
  const res = mapMeta.resolution || 0.025;
  const isDark = isDarkThemeActive();

  // 1. Sàn kho đã beautify 4× kiểu XLOC:
  //    Ở chế độ điều hướng, ưu tiên bản đồ tĩnh PGM (giữ nguyên vùng unknown=205 để phòng nổi trên lưới XLOC,
  //    vì map_server thường chuyển unknown=205 sang trắng=255 khi free_thresh=0.25).
  const preferStaticPgm = mapLoaded && (
    !liveMapLoaded ||
    (mapImage.naturalWidth === liveMapMeta.width && mapImage.naturalHeight === liveMapMeta.height)
  );
  if (preferStaticPgm) {
    const cleanStatic = getBeautifiedMapCanvas(mapImage, isDark);
    ctx.save();
    ctx.imageSmoothingEnabled = Boolean(cleanStatic);
    ctx.drawImage(cleanStatic || mapImage, 0, 0, mw, mh);
    ctx.restore();
  } else if (liveMapLoaded && liveMapMeta.width > 0) {
    const cleanLive = getBeautifiedMapCanvas(liveMapImage, isDark);
    drawGridImageWorldAligned(cleanLive || liveMapImage, liveMapMeta, 1.0, Boolean(cleanLive));
  } else {
    const topLeft = worldToMapPixel(-3.4, 2.0);
    const botRight = worldToMapPixel(3.4, -2.0);
    const roomW = botRight.x - topLeft.x;
    const roomH = botRight.y - topLeft.y;
    ctx.fillStyle = isDark ? "#172236" : "#ffffff";
    ctx.fillRect(topLeft.x, topLeft.y, roomW, roomH);
    ctx.strokeStyle = isDark ? "#94a3b8" : "#1e293b";
    ctx.lineWidth = 0.15 / res;
    ctx.strokeRect(topLeft.x, topLeft.y, roomW, roomH);
  }

  // 2. Lưới tọa độ 1.0m tinh tế bên trong sàn kho
  ctx.strokeStyle = isDark ? "rgba(148, 163, 184, 0.10)" : "rgba(148, 163, 184, 0.16)";
  ctx.lineWidth = 0.8 / viewTransform.scale;
  const ox = mapMeta.origin[0];
  const oy = mapMeta.origin[1];
  const worldW = mw * res;
  const worldH = mh * res;
  const minX = Math.floor(ox) - 1;
  const maxX = Math.ceil(ox + worldW) + 1;
  const minY = Math.floor(oy) - 1;
  const maxY = Math.ceil(oy + worldH) + 1;
  for (let x = minX; x <= maxX; x += 1.0) {
    const p1 = worldToMapPixel(x, minY);
    const p2 = worldToMapPixel(x, maxY);
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.stroke();
  }
  for (let y = minY; y <= maxY; y += 1.0) {
    const p1 = worldToMapPixel(minX, y);
    const p2 = worldToMapPixel(maxX, y);
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.stroke();
  }
}

// ── 3. VẼ TRẠM HOME & KỆ HÀNG PHẲNG KIẾN TRÚC XLOC ──────────────────────────────
function drawMapZoneLabel(x, y, text, dotColor, textColor, outwardDir = [0, -1], fontSizePx = 10.5) {
  const isDark = isDarkThemeActive();
  const inv = 1.0 / (viewTransform.scale || 1.0);
  const fontPx = fontSizePx * inv;
  const rotRad = ((viewTransform.rotDeg || 0) * Math.PI) / 180;

  // Xác định hướng vươn ra ngoài trên màn hình sau khi xoay map để chữ không bao giờ đè lên kệ
  const nx = outwardDir[0];
  const ny = outwardDir[1];
  const sx = nx * Math.cos(rotRad) - ny * Math.sin(rotRad);
  const sy = nx * Math.sin(rotRad) + ny * Math.cos(rotRad);

  let align = "center";
  let baseline = "middle";
  if (Math.abs(sx) >= Math.abs(sy)) {
    align = sx < 0 ? "right" : "left";
    baseline = "middle";
  } else {
    align = "center";
    baseline = sy < 0 ? "bottom" : "top";
  }

  ctx.save();
  ctx.translate(x, y);
  if (rotRad) ctx.rotate(-rotRad);

  ctx.font = `600 ${fontPx.toFixed(2)}px Inter, sans-serif`;
  ctx.textBaseline = baseline;
  const tw = ctx.measureText(text).width;
  const dotR = dotColor ? 2.4 * inv : 0;
  const dotGap = dotColor ? 4.5 * inv : 0;

  let textX = 0;
  let dotX = 0;
  let dotY = 0;
  if (baseline === "bottom") dotY = -fontPx * 0.48;
  else if (baseline === "top") dotY = fontPx * 0.48;

  if (align === "center") {
    const totalW = dotColor ? (dotR * 2 + dotGap + tw) : tw;
    if (dotColor) {
      dotX = -totalW / 2 + dotR;
      textX = dotX + dotR + dotGap;
      ctx.textAlign = "left";
    } else {
      ctx.textAlign = "center";
    }
  } else if (align === "left") {
    if (dotColor) {
      dotX = dotR;
      textX = dotR * 2 + dotGap;
    }
    ctx.textAlign = "left";
  } else {
    // align === "right": đặt chữ sát phải, chấm màu nằm trước chữ
    textX = 0;
    dotX = -tw - dotGap - dotR;
    ctx.textAlign = "right";
  }

  // Viền halo mảnh tiệp màu nền để chữ luôn sắc nét mà không cần khung bầu dục thô
  ctx.lineJoin = "round";
  ctx.lineWidth = 3.0 * inv;
  ctx.strokeStyle = isDark ? "rgba(15, 23, 42, 0.92)" : "rgba(255, 255, 255, 0.94)";
  ctx.strokeText(text, textX, 0);

  ctx.fillStyle = textColor || (isDark ? "#cbd5e1" : "#334155");
  ctx.fillText(text, textX, 0);

  if (dotColor) {
    ctx.beginPath();
    ctx.arc(dotX, dotY, dotR, 0, Math.PI * 2);
    ctx.fillStyle = dotColor;
    ctx.fill();
  }

  ctx.restore();
}

function getShelfZonePalette(key, fallbackHex, isDark) {
  if (key === "ke_in") {
    return isDark
      ? { fill: "rgba(16, 185, 129, 0.13)", occ: "rgba(16, 185, 129, 0.24)", border: "rgba(52, 211, 153, 0.58)", div: "rgba(52, 211, 153, 0.26)", dot: "#34d399", text: "#a7f3d0" }
      : { fill: "rgba(16, 185, 129, 0.09)", occ: "rgba(16, 185, 129, 0.18)", border: "rgba(5, 150, 105, 0.62)", div: "rgba(5, 150, 105, 0.24)", dot: "#10b981", text: "#065f46" };
  }
  if (key.startsWith("ke_out")) {
    return isDark
      ? { fill: "rgba(249, 115, 22, 0.13)", occ: "rgba(249, 115, 22, 0.24)", border: "rgba(251, 146, 60, 0.58)", div: "rgba(251, 146, 60, 0.26)", dot: "#fb923c", text: "#fed7aa" }
      : { fill: "rgba(249, 115, 22, 0.09)", occ: "rgba(249, 115, 22, 0.18)", border: "rgba(217, 119, 6, 0.62)", div: "rgba(217, 119, 6, 0.24)", dot: "#f97316", text: "#9a3412" };
  }
  // Mặc định: Kệ Lưu kho (xanh dương tinh tế)
  return isDark
    ? { fill: "rgba(59, 130, 246, 0.13)", occ: "rgba(59, 130, 246, 0.24)", border: "rgba(96, 165, 250, 0.58)", div: "rgba(96, 165, 250, 0.26)", dot: "#60a5fa", text: "#bfdbfe" }
    : { fill: "rgba(59, 130, 246, 0.08)", occ: "rgba(59, 130, 246, 0.17)", border: "rgba(37, 99, 235, 0.58)", div: "rgba(37, 99, 235, 0.24)", dot: "#3b82f6", text: "#1e40af" };
}

function _rotateLocalVec(lx, ly, rad) {
  if (!rad) return [lx, ly];
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [lx * c - ly * s, lx * s + ly * c];
}

function _getShelfSlotCenterPx(tagId) {
  const layout = mapLayout || DEFAULT_SIM_LAYOUT;
  const shelves = Array.isArray(layout?.shelves) ? layout.shelves : [];
  const res = mapMeta.resolution || 0.025;
  const tidNum = Number(tagId);
  for (const s of shelves) {
    const tids = Array.isArray(s.tag_ids) ? s.tag_ids : [];
    const idx = tids.findIndex((t) => Number(t) === tidNum);
    if (idx < 0 || !Array.isArray(s.center)) continue;
    const p = worldToMapPixel(s.center[0], s.center[1]);
    const totalW = (Number(s.width_m) || 0.24) / res;
    const totalH = (Number(s.depth_m) || 0.18) / res;
    const nCols = Math.max(1, tids.length);
    let lx = 0, ly = 0;
    if (!s.is_vertical) {
      const sw = totalW / nCols;
      lx = -totalW / 2 + (idx + 0.5) * sw;
    } else {
      const sh = totalH / nCols;
      ly = -totalH / 2 + (idx + 0.5) * sh;
    }
    const angRad = ((Number(s.angle_deg) || 0) * Math.PI) / 180;
    const [rx, ry] = _rotateLocalVec(lx, ly, angRad);
    return { x: p.x + rx, y: p.y + ry };
  }
  return null;
}

function drawWarehouseLandmarks() {
  const res = mapMeta.resolution || 0.025;
  const layout = mapLayout || DEFAULT_SIM_LAYOUT;
  const isDark = isDarkThemeActive();
  const inv = 1.0 / (viewTransform.scale || 1.0);

  // A. Trạm HOME kiểu sàn đỗ kiến trúc XLOC (hỗ trợ xoay thẳng song song tường phòng qua angle_deg)
  if (layout.home) {
    const homeP = worldToMapPixel(layout.home.x ?? 0.0, layout.home.y ?? 0.0);
    const homeSize = (layout.home.size_m || 0.50) / res;
    const half = homeSize / 2;
    const rad = Math.min(homeSize * 0.14, 4 * inv);
    const homeAngRad = ((Number(layout.home.angle_deg) || 0) * Math.PI) / 180;

    ctx.save();
    ctx.translate(homeP.x, homeP.y);
    if (homeAngRad) ctx.rotate(homeAngRad);

    drawRoundedRectPath(ctx, -half, -half, homeSize, homeSize, rad);
    ctx.fillStyle = isDark ? "rgba(16, 185, 129, 0.11)" : "rgba(16, 185, 129, 0.08)";
    ctx.fill();
    ctx.strokeStyle = isDark ? "rgba(52, 211, 153, 0.45)" : "rgba(13, 148, 136, 0.48)";
    ctx.lineWidth = 1.1 * inv;
    ctx.stroke();

    // Tâm định vị đồng tâm mảnh bên trong ô HOME
    const ringR = Math.min(homeSize * 0.24, 10 * inv);
    const crossR = ringR * 1.35;
    ctx.strokeStyle = isDark ? "rgba(52, 211, 153, 0.24)" : "rgba(13, 148, 136, 0.24)";
    ctx.lineWidth = 0.9 * inv;
    ctx.beginPath();
    ctx.arc(0, 0, ringR, 0, Math.PI * 2);
    ctx.moveTo(-crossR, 0);
    ctx.lineTo(crossR, 0);
    ctx.moveTo(0, -crossR);
    ctx.lineTo(0, crossR);
    ctx.stroke();
    ctx.restore();

    const hSide = layout.home.label_side || "bottom";
    const gap = 5.5 * inv;
    let locOff = [0, half + gap];
    let locDir = [0, 1];
    if (hSide === "top") { locOff = [0, -(half + gap)]; locDir = [0, -1]; }
    else if (hSide === "left") { locOff = [-(half + gap), 0]; locDir = [-1, 0]; }
    else if (hSide === "right") { locOff = [half + gap, 0]; locDir = [1, 0]; }
    const [oxL, oyL] = _rotateLocalVec(locOff[0], locOff[1], homeAngRad);
    const [dxL, dyL] = _rotateLocalVec(locDir[0], locDir[1], homeAngRad);

    drawMapZoneLabel(
      homeP.x + oxL,
      homeP.y + oyL,
      "HOME",
      isDark ? "#34d399" : "#10b981",
      isDark ? "#6ee7b7" : "#0f766e",
      [dxL, dyL],
      9.8
    );
  }

  // B. Danh sách các kệ hàng phẳng kiến trúc XLOC (song song tường phòng qua angle_deg)
  const shelves = Array.isArray(layout.shelves) ? layout.shelves : [];
  for (const s of shelves) {
    drawShelfWithSlots({
      key: s.key,
      name: s.name,
      center: s.center,
      width_m: s.width_m,
      depth_m: s.depth_m,
      angle_deg: Number(s.angle_deg) || 0,
      is_vertical: Boolean(s.is_vertical),
      label_side: s.label_side || "top",
      theme_color: s.theme_color || "#2563eb",
      tag_ids: s.tag_ids || [0, 1, 2],
      res: res,
    });
  }
}

// Hàm vẽ 1 Kệ kiến trúc phẳng kiểu XLOC (tông pastel dịu, viền mảnh 1px, hỗ trợ xoay song song tường phòng)
function drawShelfWithSlots({ key, name, center, width_m, depth_m, angle_deg = 0, is_vertical, label_side, theme_color, tag_ids, res }) {
  const p = worldToMapPixel(center[0], center[1]);
  const totalW = width_m / res;
  const totalH = depth_m / res;
  const halfW = totalW / 2;
  const halfH = totalH / 2;
  const nCols = Math.max(1, Array.isArray(tag_ids) ? tag_ids.length : 1);
  const isDark = isDarkThemeActive();
  const inv = 1.0 / (viewTransform.scale || 1.0);
  const outerRad = Math.min(Math.min(totalW, totalH) * 0.16, 3.5 * inv);
  const pal = getShelfZonePalette(key, theme_color, isDark);
  const angRad = (Number(angle_deg) * Math.PI) / 180;

  // 1. Lấy dữ liệu tồn kho của từng cột
  let occCount = 0;
  const slotOccupancies = new Array(nCols).fill(false);
  const sourceData = key.startsWith("ke_out") ? racksOutData[key] : racksInData[key];
  if (sourceData && sourceData.slots) {
    for (let i = 0; i < nCols; i++) {
      const tid = tag_ids[i];
      if (sourceData.slots[tid]?.occupied) {
        slotOccupancies[i] = true;
        occCount++;
      }
    }
  }

  // 2. Vẽ khung kệ trong hệ tọa độ cục bộ đã xoay song song tường
  ctx.save();
  ctx.translate(p.x, p.y);
  if (angRad) ctx.rotate(angRad);

  ctx.save();
  drawRoundedRectPath(ctx, -halfW, -halfH, totalW, totalH, outerRad);
  ctx.fillStyle = pal.fill;
  ctx.fill();
  ctx.clip();

  for (let i = 0; i < nCols; i++) {
    let sx, sy, sw, sh;
    if (!is_vertical) {
      sw = totalW / nCols;
      sh = totalH;
      sx = -halfW + i * sw;
      sy = -halfH;
    } else {
      sw = totalW;
      sh = totalH / nCols;
      sx = -halfW;
      sy = -halfH + i * sh;
    }

    if (slotOccupancies[i]) {
      ctx.fillStyle = pal.occ;
      ctx.fillRect(sx, sy, sw, sh);
    } else {
      const cx = sx + sw / 2;
      const cy = sy + sh / 2;
      const arm = Math.min(Math.min(sw, sh) * 0.14, 3.2 * inv);
      ctx.strokeStyle = pal.div;
      ctx.lineWidth = 0.9 * inv;
      ctx.beginPath();
      ctx.moveTo(cx - arm, cy);
      ctx.lineTo(cx + arm, cy);
      ctx.moveTo(cx, cy - arm);
      ctx.lineTo(cx, cy + arm);
      ctx.stroke();
    }

    if (i > 0) {
      ctx.strokeStyle = pal.div;
      ctx.lineWidth = 1.0 * inv;
      ctx.beginPath();
      if (!is_vertical) {
        ctx.moveTo(sx, -halfH);
        ctx.lineTo(sx, halfH);
      } else {
        ctx.moveTo(-halfW, sy);
        ctx.lineTo(halfW, sy);
      }
      ctx.stroke();
    }
  }
  ctx.restore();

  // 3. Viền khung kệ mảnh sắc nét kiểu CAD XLOC
  drawRoundedRectPath(ctx, -halfW, -halfH, totalW, totalH, outerRad);
  ctx.strokeStyle = pal.border;
  ctx.lineWidth = 1.15 * inv;
  ctx.stroke();
  ctx.restore();

  // 4. Nhãn tên kệ tối giản kiểu XLOC (tự xoay vector đặt nhãn theo đúng cạnh ngoài của kệ)
  const shortLabelMap = {
    ke_in: "Kệ IN",
    ke_1: "Lưu kho",
    ke_out_1: "OUT 1",
    ke_out_2: "OUT 2",
  };
  const dispName = shortLabelMap[key] || name;
  const labelText = nCols > 1 ? `${dispName} ${occCount}/${nCols}` : dispName;
  const gap = 5.5 * inv;
  let locOff = [0, -(halfH + gap)];
  let locDir = [0, -1];
  if (label_side === "bottom") {
    locOff = [0, halfH + gap];
    locDir = [0, 1];
  } else if (label_side === "left") {
    locOff = [-(halfW + gap), 0];
    locDir = [-1, 0];
  } else if (label_side === "right") {
    locOff = [halfW + gap, 0];
    locDir = [1, 0];
  }
  const [oxL, oyL] = _rotateLocalVec(locOff[0], locOff[1], angRad);
  const [dxL, dyL] = _rotateLocalVec(locDir[0], locDir[1], angRad);
  drawMapZoneLabel(p.x + oxL, p.y + oyL, labelText, pal.dot, pal.text, [dxL, dyL], 10.2);
}

// Khởi tạo hình ảnh Robot thật trong mô phỏng (render trực tiếp từ real_robot.urdf & STL meshes)
const ROBOT_SPRITE_VER = "20261118_v2";
const userRobotImg = new Image();
userRobotImg.src = `/user_robot_sprite.png?v=${ROBOT_SPRITE_VER}`;
let userRobotImgLoaded = false;
userRobotImg.onload = () => {
  userRobotImgLoaded = true;
  requestRender();
};

const robotBaseImg = new Image();
robotBaseImg.src = `/robot_base_sprite.png?v=${ROBOT_SPRITE_VER}`;
let robotBaseImgLoaded = false;
robotBaseImg.onload = () => {
  robotBaseImgLoaded = true;
  requestRender();
};

function drawArticulatedArmOverlay(res, joints, hasBox) {
  const sh = Number(joints[1]) || 0.0;
  const el = Number(joints[2]) || 0.0;
  const gripL = Number(joints[3]) || 0.0;
  const gripR = Number(joints[4]) || 0.0;

  const xSh = 0.09331 / res;
  const ySh = 0.0;
  const l1 = 0.10000 / res;
  const xEl = xSh + l1 * Math.cos(sh);
  const yEl = ySh - l1 * Math.sin(sh); // Canvas +Y hướng xuống (-Y robot)
  const phi2 = sh + el;

  const invScale = 1.0 / (viewTransform.scale || 1.0);
  const strokeW = Math.max(0.4, 1.0 * invScale);

  // Đốt arm_link_1 (shoulder -> elbow)
  ctx.save();
  ctx.translate(xSh, ySh);
  ctx.rotate(-sh);
  const w1 = 0.032 / res;
  ctx.fillStyle = "#8a929e";
  ctx.strokeStyle = "#334155";
  ctx.lineWidth = strokeW;
  ctx.beginPath();
  ctx.roundRect(-0.016 / res, -w1 / 2, l1 + 0.032 / res, w1, w1 * 0.48);
  ctx.fill();
  ctx.stroke();
  // Khớp vai
  ctx.fillStyle = "#cbd5e1";
  ctx.beginPath();
  ctx.arc(0, 0, 0.008 / res, 0, Math.PI * 2);
  ctx.fill();
  ctx.restore();

  // Đốt arm_link_2 + gripper_base + 2 ngón kẹp màu cam + hộp hàng (nếu đang giữ)
  ctx.save();
  ctx.translate(xEl, yEl);
  ctx.rotate(-phi2);

  // Hộp hàng vàng 5 cm tại tâm má kẹp răng cưa L2 = 0.163 m
  if (hasBox) {
    const bSz = 0.050 / res;
    const bx = 0.16300 / res;
    ctx.fillStyle = "#facc15";
    ctx.strokeStyle = "#a16207";
    ctx.lineWidth = strokeW;
    ctx.fillRect(bx - bSz / 2, -bSz / 2, bSz, bSz);
    ctx.strokeRect(bx - bSz / 2, -bSz / 2, bSz, bSz);
    // Marker nhỏ trên nắp hộp
    ctx.fillStyle = "#0f172a";
    ctx.fillRect(bx - bSz * 0.22, -bSz * 0.22, bSz * 0.44, bSz * 0.44);
    ctx.fillStyle = "#f8fafc";
    ctx.fillRect(bx - bSz * 0.10, -bSz * 0.10, bSz * 0.20, bSz * 0.20);
  }

  // Cánh tay 2 (elbow -> gripper_base)
  const w2 = 0.030 / res;
  ctx.fillStyle = "#949ca8";
  ctx.strokeStyle = "#334155";
  ctx.lineWidth = strokeW;
  ctx.beginPath();
  ctx.roundRect(-0.015 / res, -w2 / 2, (0.05874 + 0.020) / res, w2, w2 * 0.48);
  ctx.fill();
  ctx.stroke();

  // Thân kẹp (gripper_base_link)
  ctx.fillStyle = "#3b4252";
  ctx.strokeStyle = "#1e293b";
  ctx.fillRect(0.056 / res, -0.020 / res, 0.068 / res, 0.040 / res);
  ctx.strokeRect(0.056 / res, -0.020 / res, 0.068 / res, 0.040 / res);

  // Khớp khuỷu
  ctx.fillStyle = "#cbd5e1";
  ctx.beginPath();
  ctx.arc(0, 0, 0.008 / res, 0, Math.PI * 2);
  ctx.fill();

  // 2 ngón kẹp răng cưa màu cam
  const jawLen = 0.086 / res;
  const jawThick = 0.010 / res;
  const pivotX = 0.09000 / res;
  const pivotY = 0.01400 / res;

  // Ngón trái (+Y robot -> -Y canvas, quay dương CCW = rotate(-gripL))
  ctx.save();
  ctx.translate(pivotX, -pivotY);
  ctx.rotate(-gripL);
  ctx.fillStyle = "#f97316";
  ctx.strokeStyle = "#9a3412";
  ctx.lineWidth = strokeW;
  ctx.fillRect(0, -jawThick / 2, jawLen, jawThick);
  ctx.strokeRect(0, -jawThick / 2, jawLen, jawThick);
  ctx.restore();

  // Ngón phải (-Y robot -> +Y canvas, quay âm CW = rotate(-gripR))
  ctx.save();
  ctx.translate(pivotX, pivotY);
  ctx.rotate(-gripR);
  ctx.fillStyle = "#f97316";
  ctx.strokeStyle = "#9a3412";
  ctx.lineWidth = strokeW;
  ctx.fillRect(0, -jawThick / 2, jawLen, jawThick);
  ctx.strokeRect(0, -jawThick / 2, jawLen, jawThick);
  ctx.restore();

  ctx.restore();
}

// Vẽ Robot AGV (Dùng chính xác mô hình 3D Robot trong mô phỏng & động học cánh tay gắp thời gian thực)
function drawRobot() {
  const p = worldToMapPixel(robotRenderPose.x, robotRenderPose.y);
  const res = mapMeta.resolution || 0.025;

  const robW = 0.30 / res;
  const robL = 0.36 / res;

  const joints = (Array.isArray(robotState.arm_joints) && robotState.arm_joints.length >= 5)
    ? robotState.arm_joints
    : [0.000, -1.8918, 1.9647, 0.48, -0.48];
  const hasBox = Boolean(robotState.attached_box && String(robotState.attached_box).trim());

  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(-robotRenderPose.yaw);

  // 1. Nón quét Camera 50 độ phía trước robot (Translucent Yellow Cone)
  ctx.fillStyle = "rgba(234, 179, 8, 0.12)";
  ctx.beginPath();
  ctx.moveTo(robL / 2, 0);
  const coneDist = 0.55 / res;
  const halfFov = (50 * Math.PI) / 360; // 25 độ
  ctx.lineTo(robL / 2 + coneDist * Math.cos(halfFov), coneDist * Math.sin(halfFov));
  ctx.lineTo(robL / 2 + coneDist * Math.cos(-halfFov), coneDist * Math.sin(-halfFov));
  ctx.closePath();
  ctx.fill();

  // 2. Luôn vẽ thân xe STL + cánh tay động theo góc khớp thực tế (đồng bộ tư thế HOME mới gập phải-hướng trước)
  if (robotBaseImgLoaded && robotBaseImg.naturalWidth > 0) {
    ctx.drawImage(robotBaseImg, -robL / 2, -robW / 2, robL, robW);
    drawArticulatedArmOverlay(res, joints, hasBox);

    // Mũi tên chỉ hướng tiến ở mũi trước robot (Cyan Heading Arrow)
    ctx.fillStyle = "#38bdf8";
    ctx.beginPath();
    ctx.moveTo(robL / 2 + 5 / viewTransform.scale, 0);
    ctx.lineTo(robL / 2 - 2 / viewTransform.scale, -3.5 / viewTransform.scale);
    ctx.lineTo(robL / 2 - 2 / viewTransform.scale, 3.5 / viewTransform.scale);
    ctx.closePath();
    ctx.fill();
  } else if (userRobotImgLoaded && userRobotImg.naturalWidth > 0) {
    ctx.drawImage(userRobotImg, -robL / 2, -robW / 2, robL, robW);
    ctx.fillStyle = "#38bdf8";
    ctx.beginPath();
    ctx.moveTo(robL / 2 + 5 / viewTransform.scale, 0);
    ctx.lineTo(robL / 2 - 2 / viewTransform.scale, -3.5 / viewTransform.scale);
    ctx.lineTo(robL / 2 - 2 / viewTransform.scale, 3.5 / viewTransform.scale);
    ctx.closePath();
    ctx.fill();
  } else {
    // Fallback: Thân xe AGV cyber chassis + Mecanum wheels
    ctx.fillStyle = "#0f172a";
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 1.8 / viewTransform.scale;
    ctx.fillRect(-robL / 2, -robW / 2, robL, robW);
    ctx.strokeRect(-robL / 2, -robW / 2, robL, robW);

    // 4 Bánh xe Mecanum ở 4 góc
    ctx.fillStyle = "#334155";
    const wheelW = robL * 0.28;
    const wheelH = robW * 0.22;
    ctx.fillRect(-robL / 2 + 1, -robW / 2 - wheelH / 2, wheelW, wheelH);
    ctx.fillRect(robL / 2 - wheelW - 1, -robW / 2 - wheelH / 2, wheelW, wheelH);
    ctx.fillRect(-robL / 2 + 1, robW / 2 - wheelH / 2, wheelW, wheelH);
    ctx.fillRect(robL / 2 - wheelW - 1, robW / 2 - wheelH / 2, wheelW, wheelH);

    // Mũi tên hướng tiến phía trước
    ctx.fillStyle = "#eab308";
    ctx.beginPath();
    ctx.moveTo(robL / 2 + 2 / viewTransform.scale, 0);
    ctx.lineTo(robL / 2 - 6 / viewTransform.scale, -4.5 / viewTransform.scale);
    ctx.lineTo(robL / 2 - 6 / viewTransform.scale, 4.5 / viewTransform.scale);
    ctx.closePath();
    ctx.fill();

    // Nhãn AGV
    ctx.fillStyle = "#38bdf8";
    ctx.font = `bold ${8 / viewTransform.scale}px Inter, sans-serif`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("AGV", 0, 0);
  }

  ctx.restore();
}

// ── 4. WEBSOCKET KẾT NỐI THỜI GIAN THỰC ─────────────────────────────────────────
function initWebSocket() {
  const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
  const wsUrl = `${protocol}//${window.location.host}/ws`;

  ws = new WebSocket(wsUrl);

  ws.onopen = () => {
    console.log("WebSocket connected to", wsUrl);
    updateRobotConnUI(true);
    // Luôn đồng bộ lại bản đồ mới nhất ngay khi WebSocket kết nối/kết nối lại sau restart server
    fetch("/api/map?t=" + Date.now())
      .then((r) => (r.ok ? r.json() : null))
      .then((meta) => {
        if (meta) applyMapMetadata(meta, true);
      })
      .catch(() => {});
    mapImage.src = "/api/map/image?v=" + Date.now();
    fetch("/api/map/live/meta?t=" + Date.now())
      .then((r) => (r.ok ? r.json() : null))
      .then((meta) => {
        if (meta && meta.version > 0) refreshLiveMapImage(meta);
      })
      .catch(() => {});
    startLiveCameraLoop();
  };

  ws.onmessage = (event) => {
    try {
      const msg = JSON.parse(event.data);
      handleWsMessage(msg);
    } catch (err) {
      console.error("Lỗi đọc message WS:", err);
    }
  };

  ws.onclose = () => {
    console.warn("WebSocket closed, tự động kết nối lại sau 2s...");
    updateRobotConnUI(false);
    setTimeout(initWebSocket, 2000);
  };

  ws.onerror = (err) => {
    console.error("WebSocket error:", err);
  };
}

function handleWsMessage(msg) {
  if (!msg || !msg.type) return;

  switch (msg.type) {
    case "robot":
    case "robot_status":
      if (msg.data) {
        const prevConn = robotState.connected;
        const prevX = robotTargetPose.x;
        const prevY = robotTargetPose.y;
        const prevYaw = robotTargetPose.yaw;
        const prevArmSt = robotState.arm_status;
        const prevBox = robotState.attached_box;
        const prevEn = robotState.enabled;
        const prevEstop = robotState.estopped;
        const prevJoints = Array.isArray(robotState.arm_joints) ? robotState.arm_joints.join(",") : "";

        robotState.connected = true;
        if (typeof msg.data.x === "number") robotTargetPose.x = msg.data.x;
        if (typeof msg.data.y === "number") robotTargetPose.y = msg.data.y;
        if (typeof msg.data.yaw === "number") robotTargetPose.yaw = msg.data.yaw;
        if (!robotRenderPoseInitialized) {
          robotRenderPose.x = robotTargetPose.x;
          robotRenderPose.y = robotTargetPose.y;
          robotRenderPose.yaw = robotTargetPose.yaw;
          robotRenderPoseInitialized = true;
        }
        robotState.speed = msg.data.linear_speed ?? robotState.speed;
        robotState.enabled = msg.data.is_enabled ?? robotState.enabled;
        robotState.estopped = msg.data.is_estopped ?? robotState.estopped;
        robotState.arm_status = msg.data.arm_status ?? robotState.arm_status;
        robotState.attached_box = msg.data.attached_box ?? robotState.attached_box;
        if (Array.isArray(msg.data.arm_joints) && msg.data.arm_joints.length >= 5) {
          robotState.arm_joints = msg.data.arm_joints;
        }
        const poseChanged =
          !prevConn ||
          Math.hypot(robotTargetPose.x - prevX, robotTargetPose.y - prevY) > 0.0015 ||
          Math.abs(normalizeAngle(robotTargetPose.yaw - prevYaw)) > 0.003;
        const jointsChanged =
          (Array.isArray(robotState.arm_joints) ? robotState.arm_joints.join(",") : "") !== prevJoints;
        const metaChanged =
          robotState.arm_status !== prevArmSt ||
          robotState.attached_box !== prevBox ||
          robotState.enabled !== prevEn ||
          robotState.estopped !== prevEstop;

        if (poseChanged || metaChanged) updateRobotPoseUI();
        if (jointsChanged || metaChanged) updateArmUI();
        if (poseChanged || jointsChanged || metaChanged) requestRender();
      }
      break;

    case "arm_status":
      if (msg.data) {
        robotState.arm_status = msg.data.status ?? robotState.arm_status;
        robotState.attached_box = msg.data.attached_box ?? robotState.attached_box;
        if (Array.isArray(msg.data.joints) && msg.data.joints.length >= 5) {
          robotState.arm_joints = msg.data.joints;
        }
        updateArmUI();
        const stStr = String(msg.data.status || "");
        if (stStr.startsWith("PICKED:") || stStr.startsWith("PLACED:")) {
          fetchSummary();
        }
      }
      break;

    case "boxes_update":
      if (msg.data && Array.isArray(msg.data.boxes)) {
        liveBoxesList = msg.data.boxes;
        renderBoxesGrid(liveBoxesList);
        if (msg.data.racks_out) {
          racksOutData = msg.data.racks_out;
          renderOutStations(msg.data.racks_out, msg.data.counts?.out_stock, msg.data.counts?.out_capacity);
        }
        if (msg.data.racks_in) {
          racksInData = msg.data.racks_in;
          renderInRacksMatrix(msg.data.racks_in, msg.data.counts?.in_stock, msg.data.counts?.in_capacity);
        }
        if (Array.isArray(msg.data.alerts)) warehouseAlerts = msg.data.alerts;
        if (msg.data.counts) warehouseCounts = msg.data.counts;
        renderWarehouseOverviewBoard();
        requestRender();
      }
      break;

    case "mission":
      if (msg.data) {
        currentMission = msg.data;
        updateWorkflowStepperUI(msg.data);
        updateMissionOrderBadges(msg.data);
        const hint = document.getElementById("arm-mission-status");
        if (hint && msg.data.status_text) hint.textContent = msg.data.status_text;
      }
      break;

    case "test_status":
      if (msg.data) {
        const stEl = document.getElementById("test-nav-status");
        if (stEl && msg.data.text) stEl.textContent = msg.data.text;
        if (msg.data.goal && typeof msg.data.goal.x === "number") {
          currentGoal = { x: msg.data.goal.x, y: msg.data.goal.y };
          requestRender();
        } else if (msg.data.running === false) {
          currentGoal = null;
          requestRender();
        }
      }
      break;

    case "scara_state":
      if (msg.data) {
        updateScaraHwBadgeUI(msg.data);
      }
      break;

    case "real_pick_status":
      if (msg.data) {
        updateRealPickStatusUI(msg.data);
      }
      break;

    case "notification":
      if (msg.data && msg.data.text) {
        const hint = document.getElementById("arm-mission-status");
        if (hint) hint.textContent = msg.data.text;
      }
      break;

    case "scan": {
      const sPts = Array.isArray(msg.data) ? msg.data : (msg.data?.points || []);
      if (Array.isArray(sPts)) {
        scanPoints = sPts;
        requestRender();
      }
      break;
    }

    case "path": {
      const pPts = Array.isArray(msg.data) ? msg.data : (msg.data?.points || []);
      if (Array.isArray(pPts)) {
        pathPoints = pPts;
        requestRender();
      }
      break;
    }

    case "astar_path": {
      const aPts = Array.isArray(msg.data) ? msg.data : (msg.data?.points || []);
      if (Array.isArray(aPts)) {
        astarPoints = aPts;
        requestRender();
      }
      break;
    }

    case "local_plan": {
      const lPts = Array.isArray(msg.data) ? msg.data : (msg.data?.points || []);
      if (Array.isArray(lPts)) {
        localPlanPoints = lPts;
        requestRender();
      }
      break;
    }

    case "trail_add":
    case "trail": {
      // Không vẽ vệt lịch sử trail lên bản đồ để bản đồ luôn sạch gọn
      trailPoints = [];
      break;
    }

    case "map_update":
      if (msg.data) refreshLiveMapImage(msg.data);
      break;

    case "map_reset":
      if (msg.data) {
        applyMapResetClientState(msg.data);
        if (msg.data.message) showMapResetToast(msg.data.message);
      }
      break;

    case "costmap_update":
      if (msg.data && msg.data.version) refreshCostmapImage(msg.data);
      break;

    case "vision_tags":
      if (msg.data && Array.isArray(msg.data.tags)) {
        const badge = document.getElementById("detected-tag-badge");
        if (badge) {
          if (msg.data.tags.length > 0) {
            const t = msg.data.tags[0];
            badge.textContent = `#${t.id} · ${Math.round(Number(t.dist || 0) * 100)} cm`;
            badge.classList.add("found");
          } else {
            badge.textContent = "Chưa thấy mã";
            badge.classList.remove("found");
          }
        }
      }
      break;

    case "aruco":
      if (msg.data && msg.data.tag_id !== undefined) {
        const badge = document.getElementById("detected-tag-badge");
        if (badge) {
          badge.textContent = `#${msg.data.tag_id} · ${Math.round(Number(msg.data.dist || 0.2) * 100)} cm`;
          badge.classList.add("found");
        }
      }
      break;

    case "history_reset":
      fetchSummary();
      break;
  }
}

// ── 5. ĐỊNH KỲ LẤY TỔNG HỢP TRẠNG THÁI (POLLING 1S) ───────────────────────────
function startPolling() {
  fetchSummary();
  if (pollTimer) clearInterval(pollTimer);
  pollTimer = setInterval(fetchSummary, 1000);
}

async function fetchSummary() {
  try {
    const res = await fetch("/api/dashboard/summary");
    if (!res.ok) return;
    const data = await res.json();
    updateDashboardUI(data);
  } catch (err) {
    console.warn("Lỗi fetch dashboard summary:", err);
  }
}

function updateDashboardUI(data) {
  if (!data) return;

  // 1. Cập nhật trạng thái Robot & Map
  if (data.robot) {
    robotState.connected = data.robot.connected;
    const wsActive = ws && ws.readyState === WebSocket.OPEN;
    if (data.robot.pose && (!wsActive || !robotRenderPoseInitialized)) {
      robotTargetPose.x = data.robot.pose.x;
      robotTargetPose.y = data.robot.pose.y;
      robotTargetPose.yaw = data.robot.pose.yaw;
      if (!robotRenderPoseInitialized) {
        robotRenderPose.x = data.robot.pose.x;
        robotRenderPose.y = data.robot.pose.y;
        robotRenderPose.yaw = data.robot.pose.yaw;
        robotRenderPoseInitialized = true;
      }
    }
    robotState.enabled = data.robot.is_enabled;
    robotState.estopped = Boolean(data.robot.is_estopped);
    robotState.nav_status = data.robot.nav_status;
    if (data.robot.arm_status) robotState.arm_status = data.robot.arm_status;
    if (data.robot.attached_box !== undefined) robotState.attached_box = data.robot.attached_box;
    if (Array.isArray(data.robot.arm_joints) && data.robot.arm_joints.length >= 5) {
      robotState.arm_joints = data.robot.arm_joints;
    }

    const isRobotActivelyMoving = Boolean(
      data.mission?.active ||
      data.real_pick?.running ||
      data.robot.is_navigating_home ||
      currentGoal
    );
    trailPoints = [];
    if (!isRobotActivelyMoving) {
      clearAllMapPaths();
    } else {
      if (data.robot.path && Array.isArray(data.robot.path)) {
        pathPoints = data.robot.path;
      }
      if (data.robot.astar_path && Array.isArray(data.robot.astar_path)) {
        astarPoints = data.robot.astar_path;
      }
      if (data.robot.local_plan && Array.isArray(data.robot.local_plan)) {
        localPlanPoints = data.robot.local_plan;
      }
    }
    if (data.robot.live_map_version > 0 && data.robot.live_map_version !== liveMapMeta.version) {
      fetch("/api/map/live/meta")
        .then((r) => (r.ok ? r.json() : null))
        .then((meta) => {
          if (meta && meta.version > 0) refreshLiveMapImage(meta);
        })
        .catch(() => {});
    }
    if (data.robot.costmap_version > 0 && data.robot.costmap_version !== costmapMeta.version) {
      fetch("/api/map/costmap/meta")
        .then((r) => (r.ok ? r.json() : null))
        .then((meta) => {
          if (meta && meta.version > 0) refreshCostmapImage(meta);
        })
        .catch(() => {});
    }

    updateRobotConnUI(data.robot.connected);
    updateRobotPoseUI();
    updateArmUI();
    updateEnableSwitchUI(data.robot.is_enabled);

    const navStatusEl = document.getElementById("stat-nav-status");
    if (navStatusEl) {
      navStatusEl.textContent = (data.robot.connected ? "🟢 " : "⚠️ ") + data.robot.nav_status;
    }
  }

  // 2. Cập nhật danh sách hộp ArUco sống
  if (Array.isArray(data.boxes)) {
    liveBoxesList = data.boxes;
    renderBoxesGrid(liveBoxesList);
  }

  // 3. Cập nhật tiến trình nhiệm vụ (Workflow Stepper + Badge Mục 2)
  if (data.mission) {
    currentMission = data.mission;
    updateWorkflowStepperUI(data.mission);
    updateMissionOrderBadges(data.mission);
    const hint = document.getElementById("arm-mission-status");
    if (hint && data.mission.status_text) hint.textContent = data.mission.status_text;
  }

  // 3a. Cập nhật trạng thái phần cứng SCARA Mega 2560 & tiến trình lấy/chuyển hàng thực tế
  if (data.scara) {
    updateScaraHwBadgeUI(data.scara);
  }
  if (data.real_pick) {
    updateRealPickStatusUI(data.real_pick, false);
  }

  // 3b. Cập nhật Kệ Out, Kệ In & Lưu Kho + Cảnh báo lỗi
  if (data.racks_out) {
    racksOutData = data.racks_out;
    renderOutStations(data.racks_out, data.counts?.out_stock, data.counts?.out_capacity);
  }
  if (data.racks_in) {
    racksInData = data.racks_in;
    renderInRacksMatrix(data.racks_in, data.counts?.in_stock, data.counts?.in_capacity);
  }
  if (Array.isArray(data.alerts)) {
    warehouseAlerts = data.alerts;
  }
  if (data.counts) {
    warehouseCounts = data.counts;
  }
  renderWarehouseOverviewBoard();

  // 5. Cập nhật danh sách thông báo
  if (data.notifications) {
    renderNotifications(data.notifications);
  }

  // Vẽ lại bản đồ khi có cập nhật
  requestRender();
}

function updateRobotConnUI(connected) {
  const el = document.getElementById("stat-robot-conn");
  const txt = document.getElementById("conn-text");
  if (!el) return;
  if (connected) {
    el.className = "robot-conn-badge online";
    if (txt) txt.textContent = "Online";
  } else {
    el.className = "robot-conn-badge offline";
    if (txt) txt.textContent = "Offline";
  }
}

function updateRobotPoseUI() {
  const el = document.getElementById("stat-robot-pose");
  if (!el) return;
  const yawDeg = Math.round(robotState.yaw * (180 / Math.PI));
  let dirLabel = "Đông (+X)";
  if (yawDeg >= 45 && yawDeg < 135) dirLabel = "Bắc (+Y)";
  else if (yawDeg >= -135 && yawDeg < -45) dirLabel = "Nam (-Y)";
  else if (Math.abs(yawDeg) >= 135) dirLabel = "Tây (-X)";
  const homeX = mapLayout?.home?.x ?? 0.0;
  const homeY = mapLayout?.home?.y ?? 0.0;
  const isHome = Math.abs(robotState.x - homeX) < 0.25 && Math.abs(robotState.y - homeY) < 0.25;
  const homeTag = isHome ? " • HOME" : "";
  el.textContent = `X: ${robotState.x.toFixed(2)}m | Y: ${robotState.y.toFixed(2)}m | Đầu: ${yawDeg}° (${dirLabel})${homeTag}`;
}

// ── NÚT GẠT ENABLE (TOGGLE SWITCH) ───────────────────────────────────────────
async function toggleEnableSwitch(checked) {
  try {
    const res = await fetch("/api/robot/enable", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ enabled: checked }),
    });
    const d = await res.json();
    if (res.ok) {
      robotState.enabled = checked;
      updateEnableSwitchUI(checked);
    } else {
      alert(d.detail || "Không thể thay đổi công tắc Enable");
      const chk = document.getElementById("enable-checkbox");
      if (chk) chk.checked = robotState.enabled;
    }
  } catch (err) {
    console.error("Lỗi toggle enable:", err);
  }
}

function updateEnableSwitchUI(enabled) {
  const chk = document.getElementById("enable-checkbox");
  const lbl = document.getElementById("enable-status-label");
  if (chk) chk.checked = !!enabled;
  if (lbl) {
    if (enabled) {
      lbl.textContent = "ON";
      lbl.className = "enable-label on";
    } else {
      lbl.textContent = "OFF";
      lbl.className = "enable-label off";
    }
  }
}

// ── 6. LÁI XE THỦ CÔNG 4 HƯỚNG + XOAY TẠI CHỖ (MECANUM) ──────────────────────
let teleopHoldTimer = null;

async function sendTeleop(vx, vy, wz = 0.0) {
  let cx = Number(vx) || 0.0;
  let cy = Number(vy) || 0.0;
  let cz = Number(wz) || 0.0;
  if (Math.abs(cz) > 0.02 && Math.abs(cx) < 0.05 && Math.abs(cy) < 0.05) {
    cx = 0.0;
    cy = 0.0;
  } else {
    if (Math.abs(cx) >= Math.abs(cy)) cy = 0.0;
    else cx = 0.0;
  }

  try {
    await fetch("/api/teleop", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ vx: cx, vy: cy, wz: cz }),
    });
  } catch (err) {
    console.error("Lỗi teleop:", err);
  }
}

async function stopTeleop() {
  await sendTeleop(0.0, 0.0, 0.0);
}

function startTeleopHold(vx, vy, wz = 0.0) {
  stopTeleopHold(false);
  sendTeleop(vx, vy, wz);
  teleopHoldTimer = setInterval(() => sendTeleop(vx, vy, wz), 140);
}

function stopTeleopHold(sendStop = true) {
  if (teleopHoldTimer) {
    clearInterval(teleopHoldTimer);
    teleopHoldTimer = null;
  }
  if (sendStop) {
    stopTeleop();
  }
}

window.addEventListener("keydown", (e) => {
  if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "KeyW", "KeyS", "KeyA", "KeyD", "KeyQ", "KeyE", "Space"].includes(e.code)) {
    const tag = document.activeElement?.tagName;
    if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
    const controlTab = document.getElementById("tab-control");
    if (!controlTab || controlTab.classList.contains("active")) {
      e.preventDefault();
      let vx = 0.0, vy = 0.0, wz = 0.0;
      if (e.code === "ArrowUp" || e.code === "KeyW") vx = 0.35;
      else if (e.code === "ArrowDown" || e.code === "KeyS") vx = -0.35;
      else if (e.code === "ArrowLeft" || e.code === "KeyA") vy = 0.35;
      else if (e.code === "ArrowRight" || e.code === "KeyD") vy = -0.35;
      else if (e.code === "KeyQ") wz = 0.70;
      else if (e.code === "KeyE") wz = -0.70;
      else if (e.code === "Space") {
        stopTeleopHold(true);
        return;
      }
      sendTeleop(vx, vy, wz);
    }
  }
});

window.addEventListener("keyup", (e) => {
  if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "KeyW", "KeyS", "KeyA", "KeyD", "KeyQ", "KeyE"].includes(e.code)) {
    stopTeleopHold(true);
  }
});

async function triggerStop() {
  try {
    const res = await fetch("/api/estop", { method: "POST" });
    if (res.ok) {
      alert("⚠️ ĐÃ KÍCH HOẠT DỪNG KHẨN CẤP (STOP/ESTOP)!");
      fetchSummary();
    }
  } catch (err) {
    console.error("Lỗi kích hoạt stop:", err);
  }
}

// ── 7. TRUNG TÂM RA LỆNH NHẬP / XUẤT KHO TRANG 2 ──────────────────────────────
function onActionChange() {
  const action = document.querySelector('input[name="mission-action"]:checked')?.value || "inbound";
  const rackSelect = document.getElementById("select-rack");
  const btnLaunch = document.getElementById("btn-dispatch-main");
  if (!rackSelect) return;

  if (action === "inbound") {
    rackSelect.innerHTML = `
      <option value="ke_1" selected>🏬 Kệ Lưu Kho (2 tầng × 2 cột • Tag #3, #4)</option>
    `;
    if (btnLaunch) {
      btnLaunch.innerHTML = '<span class="launch-icon">📥</span><span class="launch-text">RA LỆNH: LẤY HÀNG TỪ KỆ IN BỎ LÊN KỆ LƯU KHO</span>';
    }
  } else {
    rackSelect.innerHTML = `
      <option value="ke_1" selected>🏬 Kệ Lưu Kho (Lấy hàng ➔ Ra Kệ OUT 1/2)</option>
    `;
    if (btnLaunch) {
      btnLaunch.innerHTML = '<span class="launch-icon">📤</span><span class="launch-text">RA LỆNH: LẤY HÀNG TỪ KỆ LƯU KHO RA KỆ OUT</span>';
    }
  }
  updateSelectedSlotHint();
}

function onRackSelectChange() {
  updateSelectedSlotHint();
}

function calculateSlotTag(rack, tier, col) {
  if (rack === "ke_in" || rack === "ke_in_1") return col === 2 ? 1 : 0;      // Tags #0, #1
  if (rack === "ke_1" || rack === "ke_in_2" || rack === "ke_luu_kho") return col === 2 ? 4 : 3; // Tags #3, #4
  if (rack === "ke_out_1") return 12;                                        // Tag #12
  if (rack === "ke_out_2") return 15;                                        // Tag #15
  if (rack === "home") return 45;
  return 0;
}

const SHELF_META_ORDER = [
  { key: "ke_in", name: "Kệ IN (Nhập Kho)", shortName: "Kệ IN", icon: "📥", zone: "in", tiers: 2, cols: 2, location: "Tường Nam Tây", tags: [0, 1] },
  { key: "ke_1", name: "Kệ Lưu Kho", shortName: "Kệ Lưu Kho", icon: "🏬", zone: "storage", tiers: 2, cols: 2, location: "Tường Nam Đông", tags: [3, 4] },
  { key: "ke_out_1", name: "Kệ OUT 1", shortName: "Kệ OUT 1", icon: "📦", zone: "out", tiers: 1, cols: 1, location: "Tường Bắc Giữa", tags: [12] },
  { key: "ke_out_2", name: "Kệ OUT 2", shortName: "Kệ OUT 2", icon: "📦", zone: "out", tiers: 1, cols: 1, location: "Tường Đông", tags: [15] },
];

function getShelfMeta(rackKey) {
  return SHELF_META_ORDER.find((s) => s.key === rackKey) || SHELF_META_ORDER[0];
}

function getSlotState(rackKey, tier, col) {
  const rk = rackKey === "ke_in_1" ? "ke_in" : (rackKey === "ke_in_2" || rackKey === "ke_luu_kho" ? "ke_1" : rackKey);
  const meta = getShelfMeta(rk);
  const store = rk.startsWith("ke_out") ? racksOutData[rk] : racksInData[rk];
  const tNum = meta.tiers === 1 ? 1 : (Number(tier) === 2 ? 2 : 1);
  const cNum = Math.max(1, Math.min(meta.cols || 2, Number(col) || 1));
  const tagId = calculateSlotTag(rk, tNum, cNum);

  const tierObj = store?.tier_slots?.[String(tNum)]?.[String(cNum)];
  if (tierObj) {
    return {
      rack: rk,
      tier: tNum,
      col: cNum,
      tag_id: tierObj.tag_id ?? tagId,
      occupied: Boolean(tierObj.occupied),
      item: tierObj.item || "",
      box_id: tierObj.box_id ?? null,
      error: Boolean(tierObj.error),
      error_msg: tierObj.error_msg || "",
      status: tierObj.error ? "error" : (tierObj.occupied ? "occupied" : "empty"),
    };
  }
  const legacy = store?.slots?.[tagId];
  const occ = tNum === 1 ? Boolean(legacy?.occupied) : false;
  const err = tNum === 1 ? Boolean(legacy?.error) : false;
  return {
    rack: rk,
    tier: tNum,
    col: cNum,
    tag_id: tagId,
    occupied: occ,
    item: occ ? (legacy?.item || "") : "",
    box_id: null,
    error: err,
    error_msg: legacy?.error_msg || "",
    status: err ? "error" : (occ ? "occupied" : "empty"),
  };
}

function countShelfOccupancy(rackKey, onlyTier = null) {
  const meta = getShelfMeta(rackKey);
  let occ = 0;
  let cap = 0;
  let err = 0;
  const tiers = onlyTier ? [onlyTier] : (meta.tiers === 2 ? [1, 2] : [1]);
  const nCols = meta.cols || 2;
  for (const t of tiers) {
    for (let c = 1; c <= nCols; c++) {
      cap++;
      const s = getSlotState(rackKey, t, c);
      if (s.occupied) occ++;
      if (s.error) err++;
    }
  }
  return { occ, cap, err };
}

function escapeHtml(str) {
  return String(str ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function setOrderMode(mode) {
  activeOrderMode = mode === "outbound" ? "outbound" : (mode === "manual" ? "manual" : "inbound");
  lastServerOrderError = "";
  manualMoveSrc = null;
  if (activeOrderMode !== "manual") manualLastMessage = "";
  const btnIn = document.getElementById("btn-mode-inbound");
  const btnOut = document.getElementById("btn-mode-outbound");
  const btnMan = document.getElementById("btn-mode-manual");
  const manBar = document.getElementById("wh-manual-bar");
  if (btnIn) btnIn.classList.toggle("active", activeOrderMode === "inbound");
  if (btnOut) btnOut.classList.toggle("active", activeOrderMode === "outbound");
  if (btnMan) btnMan.classList.toggle("active", activeOrderMode === "manual");
  if (manBar) manBar.style.display = activeOrderMode === "manual" ? "flex" : "none";
  renderWarehouseOverviewBoard();
  requestRender();
}

function setManualEditTool(tool) {
  manualEditTool = tool === "move" ? "move" : "toggle";
  manualMoveSrc = null;
  manualLastMessage = "";
  const btnTog = document.getElementById("btn-manual-toggle");
  const btnMov = document.getElementById("btn-manual-move");
  if (btnTog) btnTog.classList.toggle("active", manualEditTool === "toggle");
  if (btnMov) btnMov.classList.toggle("active", manualEditTool === "move");
  renderWarehouseOverviewBoard();
}

async function onManualSlotClick(rackKey, tier, col) {
  if (manualEditBusy) return;
  const s = getSlotState(rackKey, tier, col);
  const fbEl = document.getElementById("wh-route-feedback");

  if (manualEditTool === "move") {
    // Chế độ chuyển hàng giữa 2 ô: bước 1 chọn ô đang có hàng -> bước 2 chọn ô trống bất kỳ
    if (!manualMoveSrc) {
      if (!s.occupied) {
        manualLastMessage = "⚠️ Hãy bấm chọn 1 ô ĐANG CÓ HÀNG trước để chuyển sang ô khác.";
        updateOrderFooterUI();
        return;
      }
      manualMoveSrc = { rack: rackKey, tier: Number(tier), col: Number(col), item: s.item || `Kiện #${s.tag_id}` };
      manualLastMessage = "";
      renderWarehouseOverviewBoard();
      return;
    }

    // Bấm lại chính ô đang chọn -> hủy chọn
    if (_isSameSlot(manualMoveSrc, { rack: rackKey, tier, col })) {
      manualMoveSrc = null;
      manualLastMessage = "Đã bỏ chọn ô chuyển.";
      renderWarehouseOverviewBoard();
      return;
    }

    // Nếu bấm vào 1 ô khác đang có hàng -> đổi nguồn sang ô đó
    if (s.occupied) {
      manualMoveSrc = { rack: rackKey, tier: Number(tier), col: Number(col), item: s.item || `Kiện #${s.tag_id}` };
      manualLastMessage = "";
      renderWarehouseOverviewBoard();
      return;
    }

    // Bấm vào ô trống -> gọi API chuyển kiện thủ công!
    const srcCopy = { ...manualMoveSrc };
    manualEditBusy = true;
    if (fbEl) {
      fbEl.className = "wh-route-feedback busy";
      fbEl.textContent = "⏳ Đang chuyển hàng thủ công...";
    }
    try {
      const res = await fetch("/api/boxes/manual_edit", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          action: "move",
          rack: srcCopy.rack,
          tier: srcCopy.tier,
          col: srcCopy.col,
          dst_rack: rackKey,
          dst_tier: Number(tier),
          dst_col: Number(col),
        }),
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok || !data.success) {
        manualLastMessage = `❌ ${data?.detail || data?.message || `HTTP ${res.status}`}`;
        updateOrderFooterUI();
        return;
      }
      manualMoveSrc = null;
      manualLastMessage = data.message || "✅ Đã chuyển hàng thủ công.";
      _applyManualBoxesPayload(data);
    } catch (err) {
      manualLastMessage = `❌ Lỗi mạng khi chuyển hàng: ${err?.message || err}`;
      updateOrderFooterUI();
    } finally {
      manualEditBusy = false;
    }
    return;
  }

  // Chế độ toggle (1 click: ô trống -> đặt thêm hàng; ô có hàng -> gỡ bỏ hàng)
  manualEditBusy = true;
  if (fbEl) {
    fbEl.className = "wh-route-feedback busy";
    fbEl.textContent = s.occupied ? "⏳ Đang gỡ hàng khỏi ô..." : "⏳ Đang đặt hàng vào ô...";
  }
  try {
    const res = await fetch("/api/boxes/manual_edit", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        action: "toggle",
        rack: rackKey,
        tier: Number(tier),
        col: Number(col),
      }),
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok || !data.success) {
      manualLastMessage = `❌ ${data?.detail || data?.message || `HTTP ${res.status}`}`;
      updateOrderFooterUI();
      return;
    }
    manualLastMessage = data.message || "✅ Đã cập nhật ô hàng.";
    _applyManualBoxesPayload(data);
  } catch (err) {
    manualLastMessage = `❌ Lỗi mạng khi cập nhật ô: ${err?.message || err}`;
    updateOrderFooterUI();
  } finally {
    manualEditBusy = false;
  }
}

function _applyManualBoxesPayload(data) {
  if (Array.isArray(data.boxes)) {
    liveBoxesList = data.boxes;
    lastBoxesSig = "";
    renderBoxesGrid(liveBoxesList);
  }
  if (data.racks_in) {
    racksInData = data.racks_in;
    renderInRacksMatrix(data.racks_in, data.counts?.in_stock, data.counts?.in_capacity);
  }
  if (data.racks_out) {
    racksOutData = data.racks_out;
    renderOutStations(data.racks_out, data.counts?.out_stock, data.counts?.out_capacity);
  }
  if (Array.isArray(data.alerts)) warehouseAlerts = data.alerts;
  if (data.counts) warehouseCounts = data.counts;
  renderWarehouseOverviewBoard();
  requestRender();
}

function _formatSlotShort(rackKey, tier, col) {
  const m = getShelfMeta(rackKey);
  if (m.zone === "out") return `${m.shortName} · Khay ${col}`;
  return `${m.shortName} · Tầng ${tier} · Cột ${col}`;
}

function _selectSlotForRole(role, rackKey, tier, col) {
  lastServerOrderError = "";
  orderSelection[activeOrderMode][role] = {
    rack: rackKey,
    tier: Number(tier),
    col: Number(col),
  };
  renderWarehouseOverviewBoard();
  requestRender();
}

function _isSameSlot(a, b) {
  return Boolean(a && b && a.rack === b.rack && Number(a.tier) === Number(b.tier) && Number(a.col) === Number(b.col));
}

function _buildSimpleShelfCard(meta, role) {
  const isManual = activeOrderMode === "manual";
  const selObj = isManual ? null : orderSelection[activeOrderMode][role];
  const tiers = meta.tiers === 2 ? [2, 1] : [1];
  const stat = countShelfOccupancy(meta.key);

  const tiersHtml = tiers.map((tNum) => {
    const tierLabel = meta.zone === "out" ? "Tầng 1" : `Tầng ${tNum}`;
    const nCols = meta.cols || 2;
    const colIndices = Array.from({ length: nCols }, (_, idx) => idx + 1);
    const cellsHtml = colIndices.map((cNum) => {
      const s = getSlotState(meta.key, tNum, cNum);
      const isSelected = !isManual && _isSameSlot(selObj, { rack: meta.key, tier: tNum, col: cNum });
      const isManualPicked = isManual && manualEditTool === "move" && _isSameSlot(manualMoveSrc, { rack: meta.key, tier: tNum, col: cNum });
      const isManualDrop = isManual && manualEditTool === "move" && Boolean(manualMoveSrc) && !s.occupied;

      const stateCls = s.error ? "error" : (s.occupied ? `occupied zone-${meta.zone}` : "empty");
      const selCls = isManual
        ? (isManualPicked ? "manual-picked" : (isManualDrop ? "manual-drop-target" : ""))
        : (isSelected ? (role === "src" ? "selected-src" : `selected-dst zone-${meta.zone}`) : "");
      const colLabel = meta.zone === "out" ? `#${s.tag_id}` : `Cột ${cNum} · #${s.tag_id}`;
      const mainText = s.error
        ? (s.occupied ? `${escapeHtml(s.item)}` : "Lỗi")
        : (s.occupied ? `${escapeHtml(s.item || ("Kiện #" + s.tag_id))}` : "Trống");
      let stateText = "";
      if (isManual) {
        if (manualEditTool === "move") {
          if (isManualPicked) stateText = "Đang chọn";
          else if (manualMoveSrc && !s.occupied) stateText = "Đặt vào đây";
        }
      } else {
        if (isSelected) stateText = role === "src" ? "Lấy" : "Đặt";
        else if (s.error) stateText = "Lỗi";
      }
      const errBtnText = s.error ? "Gỡ" : "Lỗi";
      const clickHandler = isManual
        ? `onManualSlotClick('${meta.key}', ${tNum}, ${cNum})`
        : `_selectSlotForRole('${role}', '${meta.key}', ${tNum}, ${cNum})`;

      return `
        <div class="wh-cell ${stateCls} ${selCls}"
             onclick="${clickHandler}"
             title="${escapeHtml(_formatSlotShort(meta.key, tNum, cNum))}">
          <div class="wh-cell-top">
            <span>${colLabel}</span>
            <button type="button" class="wh-cell-err-btn"
                    onclick="toggleSlotError('${meta.key}', ${tNum}, ${cNum}, event)"
                    title="${s.error ? "Gỡ lỗi" : "Báo lỗi"}">${errBtnText}</button>
          </div>
          <div class="wh-cell-main">${mainText}</div>
          ${stateText ? `<div class="wh-cell-state">${escapeHtml(stateText)}</div>` : ""}
        </div>
      `;
    }).join("");

    return `
      <div class="wh-tier-block">
        <div class="wh-tier-heading">${tierLabel}</div>
        <div class="wh-tier-grid" style="grid-template-columns: repeat(${nCols}, minmax(0, 1fr));">${cellsHtml}</div>
      </div>
    `;
  }).join("");

  return `
    <div class="wh-shelf-box zone-${meta.zone}">
      <div class="wh-shelf-box-head">
        <span class="wh-shelf-box-name">${escapeHtml(meta.shortName)}</span>
        <span class="wh-shelf-box-sub">${stat.occ}/${stat.cap}</span>
      </div>
      ${tiersHtml}
    </div>
  `;
}

function validateCurrentOrderSelection() {
  const mode = activeOrderMode;
  const sel = orderSelection[mode];
  if (!sel.src || !sel.dst) {
    return {
      valid: false,
      errorText: !sel.src && !sel.dst
        ? ""
        : (!sel.src ? "Chưa chọn ô lấy" : "Chưa chọn ô đặt"),
    };
  }

  const srcS = getSlotState(sel.src.rack, sel.src.tier, sel.src.col);
  const dstS = getSlotState(sel.dst.rack, sel.dst.tier, sel.dst.col);
  const errors = [];

  if (srcS.error) errors.push(`Ô nguồn đang có lỗi (${srcS.error_msg || "cần kiểm tra"}).`);
  else if (!srcS.occupied) errors.push(`Ô nguồn (${_formatSlotShort(sel.src.rack, sel.src.tier, sel.src.col)}) đang trống.`);

  if (dstS.error) errors.push(`Ô đích đang có lỗi (${dstS.error_msg || "cần kiểm tra"}).`);
  else if (dstS.occupied) errors.push(`Ô đích (${_formatSlotShort(sel.dst.rack, sel.dst.tier, sel.dst.col)}) đã có hàng (${dstS.item || "kiện hàng"}).`);

  if (_isSameSlot(sel.src, sel.dst)) errors.push("Ô nguồn và ô đích trùng nhau.");
  if (robotState.attached_box) errors.push(`Tay máy đang giữ ${robotState.attached_box}.`);
  if (robotState.estopped) errors.push("Robot đang dừng khẩn cấp (E-STOP).");
  else if (!robotState.enabled) errors.push("Công tắc ENABLE đang tắt.");

  return {
    valid: errors.length === 0,
    errorText: errors.join(" "),
    srcS,
    dstS,
  };
}

function renderWarehouseOverviewBoard() {
  const srcContainer = document.getElementById("wh-src-shelves");
  const dstContainer = document.getElementById("wh-dst-shelves");
  if (!srcContainer || !dstContainer) return;

  const isManual = activeOrderMode === "manual";
  const isIn = activeOrderMode === "inbound";
  const srcKeys = isManual ? ["ke_in", "ke_1"] : (isIn ? ["ke_in"] : ["ke_1"]);
  const dstKeys = isManual ? ["ke_out_1", "ke_out_2"] : (isIn ? ["ke_1"] : ["ke_out_1", "ke_out_2"]);

  // Cập nhật tiêu đề & số lượng tồn gọn gàng cho 2 cột
  const sumKeys = (keys) => keys.reduce(
    (acc, rk) => {
      const st = countShelfOccupancy(rk);
      return { occ: acc.occ + st.occ, cap: acc.cap + st.cap };
    },
    { occ: 0, cap: 0 }
  );
  const srcSum = sumKeys(srcKeys);
  const dstSum = sumKeys(dstKeys);

  const srcTitleEl = document.getElementById("wh-src-panel-title");
  const dstTitleEl = document.getElementById("wh-dst-panel-title");
  const srcCountEl = document.getElementById("wh-src-panel-count");
  const dstCountEl = document.getElementById("wh-dst-panel-count");
  if (srcTitleEl) {
    srcTitleEl.textContent = isManual
      ? "Kệ IN & Lưu kho"
      : (isIn ? "1. Lấy hàng — Kệ IN" : "1. Lấy hàng — Lưu kho");
  }
  if (dstTitleEl) {
    dstTitleEl.textContent = isManual
      ? "Kệ OUT 1 & 2"
      : (isIn ? "2. Đặt hàng — Lưu kho" : "2. Đặt hàng — Kệ OUT");
  }
  if (srcCountEl) srcCountEl.textContent = `${srcSum.occ}/${srcSum.cap}`;
  if (dstCountEl) dstCountEl.textContent = `${dstSum.occ}/${dstSum.cap}`;

  // Thanh cảnh báo lỗi kho (chỉ hiện khi thực sự có lỗi)
  const errStrip = document.getElementById("wh-error-strip");
  if (errStrip) {
    const visibleRacks = new Set([...srcKeys, ...dstKeys, "corridor"]);
    const relAlerts = (warehouseAlerts || []).filter((a) => !a.rack || visibleRacks.has(a.rack));
    if (relAlerts.length === 0) {
      errStrip.style.display = "none";
      errStrip.innerHTML = "";
    } else {
      errStrip.style.display = "flex";
      const lines = relAlerts.map((a) => `<div>Lỗi: ${escapeHtml(a.message)}</div>`).join("");
      errStrip.innerHTML = `
        <div class="wh-error-strip-list">${lines}</div>
        <button type="button" class="wh-error-clear-btn" onclick="clearAllSlotErrors()">Gỡ lỗi</button>
      `;
    }
  }

  // Render đúng các kệ liên quan của chế độ hiện tại
  srcContainer.innerHTML = srcKeys.map((rk) => _buildSimpleShelfCard(getShelfMeta(rk), "src")).join("");
  dstContainer.innerHTML = dstKeys.map((rk) => _buildSimpleShelfCard(getShelfMeta(rk), "dst")).join("");

  // Cập nhật thanh hành động dưới cùng
  updateOrderFooterUI();
}

function updateOrderFooterUI() {
  const routeEl = document.getElementById("wh-route-line");
  const fbEl = document.getElementById("wh-route-feedback");
  const btnEl = document.getElementById("btn-order-launch");
  if (!routeEl || !fbEl || !btnEl) return;

  if (activeOrderMode === "manual") {
    btnEl.className = "wh-launch-btn manual";
    btnEl.textContent = "Reset mặc định";
    btnEl.disabled = Boolean(currentMission?.active);
    if (manualEditTool === "move") {
      if (manualMoveSrc) {
        routeEl.innerHTML = `<b>${escapeHtml(manualMoveSrc.item)}</b> <span class="route-arrow">→</span> Chọn ô trống`;
      } else {
        routeEl.textContent = "Chọn ô có hàng → Chọn ô trống";
      }
    } else {
      routeEl.textContent = "Bấm ô trống để thêm · Bấm ô có hàng để gỡ";
    }
    if (manualLastMessage) {
      const isErr = manualLastMessage.startsWith("❌") || manualLastMessage.startsWith("⚠️");
      fbEl.className = `wh-route-feedback ${isErr ? "err" : "ok"}`;
      fbEl.textContent = manualLastMessage;
    } else {
      fbEl.className = "wh-route-feedback";
      fbEl.textContent = "";
    }
    return;
  }

  const isIn = activeOrderMode === "inbound";
  const sel = orderSelection[activeOrderMode];
  const check = validateCurrentOrderSelection();

  btnEl.className = `wh-launch-btn ${isIn ? "in" : "out"}`;
  btnEl.textContent = currentMission?.active
    ? "Đang chạy..."
    : (isIn ? "Nhập kho" : "Xuất kho");

  if (sel.src || sel.dst) {
    const srcS = sel.src ? getSlotState(sel.src.rack, sel.src.tier, sel.src.col) : null;
    const srcLabel = sel.src
      ? `${_formatSlotShort(sel.src.rack, sel.src.tier, sel.src.col)}${srcS?.occupied && srcS?.item ? ` (${srcS.item})` : ""}`
      : "Chưa chọn lấy";
    const dstLabel = sel.dst
      ? _formatSlotShort(sel.dst.rack, sel.dst.tier, sel.dst.col)
      : "Chưa chọn đặt";
    routeEl.innerHTML = `${escapeHtml(srcLabel)}<span class="route-arrow">→</span>${escapeHtml(dstLabel)}`;
  } else {
    routeEl.textContent = "Chọn ô lấy và ô đặt";
  }

  if (currentMission?.active) {
    fbEl.className = "wh-route-feedback busy";
    fbEl.textContent = currentMission.status_text || "Đang điều phối robot...";
    btnEl.disabled = true;
    return;
  }

  if (lastServerOrderError) {
    fbEl.className = "wh-route-feedback err";
    fbEl.textContent = lastServerOrderError;
    btnEl.disabled = !check.valid;
    return;
  }

  if (!check.valid) {
    fbEl.className = `wh-route-feedback ${(sel.src && sel.dst) ? "err" : ""}`;
    fbEl.textContent = check.errorText;
    btnEl.disabled = true;
  } else {
    fbEl.className = "wh-route-feedback ok";
    fbEl.textContent = isIn ? "Sẵn sàng nhập kho." : "Sẵn sàng xuất kho.";
    btnEl.disabled = false;
  }
}

function updateMissionOrderBadges(mission) {
  updateOrderFooterUI();
}

function updateInboundPreview() {
  renderWarehouseOverviewBoard();
}

function updateOutboundPreview() {
  renderWarehouseOverviewBoard();
}

async function toggleSlotError(rackKey, tier, col, ev) {
  if (ev) ev.stopPropagation();
  const s = getSlotState(rackKey, tier, col);
  const reason = !s.error
    ? (s.occupied ? `Hàng lỗi (${s.item || "kiện trên ô"})` : "Ô kệ lỗi")
    : "";
  try {
    const res = await fetch("/api/racks/slot_error", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        rack: rackKey,
        tier: Number(tier),
        col: Number(col),
        has_error: !s.error,
        reason,
      }),
    });
    if (res.ok) await fetchSummary();
  } catch (err) {
    console.error("Lỗi gắn/gỡ lỗi ô:", err);
  }
}

async function clearAllSlotErrors() {
  try {
    const res = await fetch("/api/racks/clear_errors", { method: "POST" });
    if (res.ok) await fetchSummary();
  } catch (err) {
    console.error("Lỗi xóa toàn bộ lỗi:", err);
  }
}

async function executeActiveOrder() {
  const mode = activeOrderMode;
  if (mode === "manual") {
    await resetBoxesInventory("default");
    return;
  }
  const sel = orderSelection[mode];
  const check = validateCurrentOrderSelection();
  if (!check.valid || !sel.src || !sel.dst) {
    updateOrderFooterUI();
    return;
  }

  lastServerOrderError = "";
  const btnEl = document.getElementById("btn-order-launch");
  const fbEl = document.getElementById("wh-route-feedback");
  if (btnEl) {
    btnEl.disabled = true;
    btnEl.textContent = "Đang phát lệnh...";
  }
  if (fbEl) {
    fbEl.className = "wh-route-feedback busy";
    fbEl.textContent = "Đang gửi lệnh tới robot...";
  }

  const approachRaw = Number(document.getElementById("rp-approach-cm")?.value);
  const approachCm = Number.isFinite(approachRaw) ? Math.max(0, Math.min(25, approachRaw)) : 10.0;
  const alignRaw = Number(document.getElementById("rp-align-cm")?.value);
  const alignCm = Number.isFinite(alignRaw) ? Math.max(15, Math.min(40, alignRaw)) : 20.0;
  const useAruco = Boolean(document.getElementById("rp-use-aruco")?.checked ?? true);
  const allowVirtual = Boolean(document.getElementById("rp-allow-virtual")?.checked ?? true);

  try {
    const res = await fetch("/api/mission/start", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        action: mode,
        from_rack: sel.src.rack,
        from_tier: sel.src.tier,
        from_col: sel.src.col,
        to_rack: sel.dst.rack,
        to_tier: sel.dst.tier,
        to_col: sel.dst.col,
        return_home: true,
        strict: true,
        approach_cm: approachCm,
        align_distance_cm: alignCm,
        use_aruco_align: useAruco,
        allow_virtual_arm: allowVirtual,
      }),
    });
    const d = await res.json();
    if (!res.ok) {
      lastServerOrderError = String(d.detail || "Không thể phát lệnh do lỗi trạng thái ô kệ.").replace(/^[❌⚠️\s]+/, "");
      updateOrderFooterUI();
      return;
    }
    if (d.success) {
      orderSelection[mode] = { src: null, dst: null };
      currentMission = d.mission;
      updateWorkflowStepperUI(d.mission);
      renderWarehouseOverviewBoard();
      requestRender();
      switchMainTab("tab-control");
    }
  } catch (err) {
    console.error("Lỗi phát lệnh:", err);
    lastServerOrderError = "Không thể kết nối tới máy chủ Web.";
    updateOrderFooterUI();
  }
}

function updateSelectedSlotHint() {
  const rack = document.getElementById("select-rack")?.value || "ke_1";
  const col = parseInt(document.getElementById("select-col")?.value || "2");
  const tagId = calculateSlotTag(rack, 1, col);

  const titleEl = document.getElementById("inspect-dest-title");
  const subEl = document.getElementById("inspect-dest-sub");
  const statusEl = document.getElementById("inspect-slot-status");

  let rackName = "Kệ Lưu Kho";
  let targetPoseStr = "X=4.29m, Y=0.00m, Yaw=-90°";
  const colIdx = Math.max(0, Math.min(1, col - 1));

  if (rack === "ke_in" || rack === "ke_in_1") {
    rackName = "Kệ IN (Nhập Kho)";
    const xs = [2.918, 3.082];
    targetPoseStr = `X=${xs[colIdx].toFixed(3)}m, Y=0.00m, Yaw=-90°`;
  } else if (rack === "ke_1" || rack === "ke_in_2") {
    rackName = "Kệ Lưu Kho";
    const xs = [4.288, 4.452];
    targetPoseStr = `X=${xs[colIdx].toFixed(3)}m, Y=0.00m, Yaw=-90°`;
  } else if (rack === "ke_out_1") {
    rackName = "Kệ OUT 1 (Xuất Hàng 1)";
    targetPoseStr = "X=2.05m, Y=0.78m, Yaw=90°";
  } else if (rack === "ke_out_2") {
    rackName = "Kệ OUT 2 (Xuất Hàng 2)";
    targetPoseStr = "X=5.10m, Y=0.86m, Yaw=0°";
  }

  const colText = (rack === "ke_out_1" || rack === "ke_out_2") ? "Ô 1 (1 tầng × 1 cột)" : (col === 2 ? "Cột 2 (Bên Phải)" : "Cột 1 (Bên Trái)");
  const action = document.querySelector('input[name="mission-action"]:checked')?.value || "inbound";

  if (titleEl) titleEl.textContent = `${rackName} - ${colText}`;
  if (subEl) {
    if (action === "inbound") {
      subEl.innerHTML = `Quy trình: 📥 <b>Kệ IN</b> ➔ 🏬 <b>${rackName} - ${colText} (${targetPoseStr})</b> ➔ 🏠 <b>Về HOME</b>`;
    } else {
      subEl.innerHTML = `Quy trình: 🏬 <b>${rackName} - ${colText} (${targetPoseStr})</b> ➔ 📤 <b>Kệ OUT 1</b> ➔ 🏠 <b>Về HOME</b>`;
    }
  }

  let isOcc = false;
  if (racksInData[rack]?.slots?.[tagId]) {
    isOcc = racksInData[rack].slots[tagId].occupied;
  } else if (racksOutData[rack]?.slots?.[tagId]) {
    isOcc = racksOutData[rack].slots[tagId].occupied;
  }

  if (statusEl) {
    if (isOcc) {
      statusEl.className = "inspect-status-pill";
      statusEl.style.background = "rgba(59, 130, 246, 0.2)";
      statusEl.style.borderColor = "#3b82f6";
      statusEl.style.color = "#93c5fd";
      statusEl.textContent = (action === "inbound")
        ? "📦 ĐÃ CÓ HÀNG (Tự chọn cột trống cùng kệ để không chồng)"
        : "📦 ĐÃ CÓ HÀNG";
    } else {
      statusEl.className = "inspect-status-pill";
      statusEl.style.background = "#000000";
      statusEl.style.borderColor = "rgba(255,255,255,0.3)";
      statusEl.style.color = "#94a3b8";
      statusEl.textContent = "🟢 TRỐNG (MÀU ĐEN)";
    }
  }

  const previewHint = document.getElementById("slot-preview-text");
  if (previewHint) {
    previewHint.innerHTML = `🎯 Mục tiêu đã chọn: <b>${rackName} - ${colText} (ArUco Tag #${tagId})</b>`;
  }
}

async function executeMission() {
  const action = document.querySelector('input[name="mission-action"]:checked')?.value || "inbound";
  const rack = document.getElementById("select-rack")?.value || "ke_1";
  const col = parseInt(document.getElementById("select-col")?.value || "2");

  try {
    const res = await fetch("/api/mission/start", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action, rack, tier: 1, col }),
    });
    const d = await res.json();
    if (!res.ok) {
      const msg = d.detail || "Không thể tạo nhiệm vụ do xung đột ô kệ.";
      alert(msg);
      return;
    }
    if (d.success) {
      currentMission = d.mission;
      updateWorkflowStepperUI(d.mission);
      // Chuyển sang Trang 1 để người dùng trực tiếp quan sát đường đi A*/MPC trên bản đồ
      switchMainTab("tab-control");
    }
  } catch (err) {
    console.error("Lỗi kích hoạt mission:", err);
  }
}

async function relocalizeHome() {
  try {
    const res = await fetch("/api/robot/relocalize", { method: "POST" });
    const d = await res.json();
    const hint = document.getElementById("arm-mission-status");
    if (!res.ok) {
      const errTxt = d.detail || "Không thể thực hiện lệnh do xung đột trạng thái hoặc ô kệ đã đầy.";
      if (hint) hint.textContent = `⚠️ ${errTxt}`;
      alert(errTxt);
      return;
    }
    if (hint && d.message) hint.textContent = d.message;
    fetchSummary();
  } catch (err) {
    console.error("Lỗi định vị HOME:", err);
  }
}

async function sendRobotHome() {
  try {
    const res = await fetch("/api/robot/home", { method: "POST" });
    const d = await res.json();
    if (d.success) {
      fetchSummary();
    }
  } catch (err) {
    console.error("Lỗi cho robot về home:", err);
  }
}

// ── TEST MOBILE ROBOT: ĐI ĐẾN KỆ KHÔNG GẮP (CHỈ NAV2) ────────────────────────
let selectedTestCol = 1;

function setTestCol(col, btnEl) {
  selectedTestCol = Number(col) || 2;
  document.querySelectorAll(".test-col-btn").forEach((b) => b.classList.remove("active"));
  if (btnEl) btnEl.classList.add("active");
}

async function testGoToShelf(targetKey) {
  const stEl = document.getElementById("test-nav-status");
  if (stEl) stEl.textContent = `⏳ Đang gửi lệnh đi tới ${targetKey.toUpperCase()} (Cột ${selectedTestCol}, không gắp)...`;
  try {
    const res = await fetch("/api/test/goto_shelf", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ target: targetKey, col: selectedTestCol, return_home: false }),
    });
    const d = await res.json();
    if (!res.ok) {
      const errTxt = d.detail || "Không thể gửi lệnh test di chuyển.";
      if (stEl) stEl.textContent = `⚠️ ${errTxt}`;
      return;
    }
    if (d.goal) {
      currentGoal = { x: d.goal.x, y: d.goal.y };
      requestRender();
    }
    if (stEl && d.message) stEl.textContent = d.message;
  } catch (err) {
    console.error("Lỗi testGoToShelf:", err);
    if (stEl) stEl.textContent = "❌ Lỗi kết nối tới máy chủ Web.";
  }
}

async function testTourAllShelves() {
  const stEl = document.getElementById("test-nav-status");
  if (stEl) stEl.textContent = `🔄 Đang khởi chạy Tour Test 4 kệ → HOME (Cột ${selectedTestCol}, không gắp)...`;
  try {
    const res = await fetch("/api/test/tour", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        stops: ["ke_in", "ke_1", "ke_out_2", "ke_out_1", "home"],
        col: selectedTestCol,
        pause_sec: 2.0,
      }),
    });
    const d = await res.json();
    if (!res.ok) {
      if (stEl) stEl.textContent = `⚠️ ${d.detail || "Không thể chạy Tour Test."}`;
      return;
    }
    if (stEl && d.message) stEl.textContent = d.message;
  } catch (err) {
    console.error("Lỗi testTourAllShelves:", err);
    if (stEl) stEl.textContent = "❌ Lỗi kết nối tới máy chủ Web.";
  }
}

async function stopTestNav() {
  const stEl = document.getElementById("test-nav-status");
  try {
    const res = await fetch("/api/test/stop", { method: "POST" });
    const d = await res.json();
    clearAllMapPaths();
    requestRender();
    if (stEl && d.message) stEl.textContent = d.message;
  } catch (err) {
    console.error("Lỗi stopTestNav:", err);
  }
}

async function quickSendTag(tagId) {
  try {
    const res = await fetch("/api/target_tag", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ tag_id: tagId }),
    });
    const d = await res.json();
    if (d.success) {
      console.log(`Đã gửi lệnh điều hướng đến Tag ID ${tagId}`);
      const hintEl = document.getElementById("slot-preview-text");
      if (hintEl) {
        hintEl.innerHTML = `🚀 Robot đang tự lập đường đi A* đến: <b>ArUco Tag #${tagId}</b>`;
      }
    }
  } catch (err) {
    console.error("Lỗi gửi tag:", err);
  }
}

function updateWorkflowStepperUI(mission) {
  const curStep = Number(mission?.step || 0);
  const pct = Math.max(0, Math.min(100, Number(mission?.progress || 0)));
  const isActive = Boolean(mission?.active);
  const statusTxt = String(mission?.status_text || "");
  const stepName = String(mission?.step_name || "Chờ nhiệm vụ mới");
  const isError = !isActive && (/lỗi|thất bại|hủy|dừng|fail|error/i.test(stepName) || /❌|🛑|lỗi|thất bại/i.test(statusTxt));
  const isDone = !isActive && !isError && (pct >= 100 || curStep >= 5 && /hoàn tất/i.test(stepName));

  for (let i = 1; i <= 5; i++) {
    const stepEl = document.getElementById(`step-${i}`);
    if (stepEl) {
      const circle = stepEl.querySelector(".mt-step-circle");
      const numStr = circle?.getAttribute("data-num") || String(i);
      if (isDone || i < curStep) {
        stepEl.className = "mt-step done";
        if (circle) circle.textContent = "✓";
      } else if (i === curStep && curStep > 0) {
        stepEl.className = "mt-step active";
        if (circle) circle.textContent = numStr;
      } else {
        stepEl.className = "mt-step";
        if (circle) circle.textContent = numStr;
      }
    }
    if (i <= 4) {
      const connEl = document.getElementById(`step-conn-${i}`);
      if (connEl) {
        connEl.className = (isDone || i < curStep) ? "mt-connector done" : "mt-connector";
      }
    }
  }

  const pillEl = document.getElementById("mt-live-pill");
  const pillTxt = document.getElementById("mt-live-pill-text");
  if (pillEl && pillTxt) {
    if (isActive) {
      pillEl.className = "mt-live-pill running";
      pillTxt.textContent = "Đang chạy";
    } else if (isError) {
      pillEl.className = "mt-live-pill error";
      pillTxt.textContent = "Đã dừng";
    } else if (isDone) {
      pillEl.className = "mt-live-pill done";
      pillTxt.textContent = "Hoàn tất";
    } else {
      pillEl.className = "mt-live-pill ready";
      pillTxt.textContent = "Sẵn sàng";
    }
  }

  const stepLabel = document.getElementById("wf-step-label");
  const detailEl = document.getElementById("wf-status-detail");
  const pctText = document.getElementById("wf-progress-text");
  const barFill = document.getElementById("wf-progress-fill");

  if (stepLabel) stepLabel.textContent = curStep === 0 && !isActive && !isError ? "Chờ lệnh" : stepName;
  if (detailEl) detailEl.textContent = (isActive || isError) ? statusTxt : "";
  if (pctText) pctText.textContent = `${pct}%`;
  if (barFill) {
    barFill.style.width = `${pct}%`;
    barFill.classList.toggle("running", isActive);
  }
}

// ── 8. QUẢN LÝ KHO & MA TRẬN 3 CỘT KỆ HÀNG TRANG 2 ───────────────────────────
function switchRackView(rackKey, btn) {
  currentRackTab = rackKey;
  document.querySelectorAll(".tab-btn-mini").forEach((b) => b.classList.remove("active"));
  if (btn) btn.classList.add("active");
  renderInRacksMatrix(racksInData);
}

function renderInRacksMatrix(racks, stockCount, capacity) {
  const container = document.getElementById("rack-matrix-container");
  const invInCount = document.getElementById("inv-in-count");
  const titleEl = document.getElementById("current-rack-title");
  if (!container) return;

  if (invInCount && stockCount !== undefined) {
    invInCount.textContent = `${stockCount} / ${capacity || 36} Kiện`;
  }

  const rack = racks[currentRackTab];
  if (!rack) return;

  const sig = `${currentRackTab}:${stockCount}:${JSON.stringify(rack.slots)}`;
  if (sig === lastInMatrixSig) return;
  lastInMatrixSig = sig;

  if (titleEl) {
    let prefix = "🏬 ";
    if (currentRackTab === "ke_in") prefix = "📥 ";
    titleEl.textContent = `${prefix}${rack.name || currentRackTab}`;
  }

  let rackColorClass = "ke-storage";
  if (currentRackTab === "ke_in") rackColorClass = "ke-in";

  let html = "";

  // Render 3 Cột Kệ (Cột 1, Cột 2, Cột 3)
  for (let col = 1; col <= 3; col++) {
    let matchedSlot = null;
    let matchedTag = null;

    for (const [tagId, s] of Object.entries(rack.slots)) {
      if (s.col === col) {
        matchedSlot = s;
        matchedTag = tagId;
        break;
      }
    }

    if (!matchedTag) {
      matchedTag = calculateSlotTag(currentRackTab, 1, col);
    }

    const isOcc = matchedSlot ? matchedSlot.occupied : false;
    const occClass = isOcc ? `occupied ${rackColorClass}` : "empty";
    const statusText = isOcc ? "CÓ HÀNG" : "TRỐNG (MÀU ĐEN)";
    const itemText = isOcc ? (matchedSlot?.item || "KIỆN HÀNG AGV") : "Ô Trống";
    const colName = col === 1 ? "Cột 1 (Bên Trái)" : (col === 2 ? "Cột 2 (Ở Giữa)" : "Cột 3 (Bên Phải)");

    html += `
      <div class="column-bay-card">
        <div class="column-bay-head">
          <span class="column-bay-title">${colName}</span>
          <span class="column-bay-tag-pill">🏷️ Tag #${matchedTag}</span>
        </div>

        <div class="column-slot-box ${occClass}" onclick="toggleSlot('${currentRackTab}', ${matchedTag})" title="Click để đảo trạng thái Có Hàng / Trống">
          <div class="slot-main-icon">${isOcc ? "📦" : "▫️"}</div>
          <div class="slot-item-code">${itemText}</div>
          <div class="slot-state-badge">${statusText}</div>
        </div>

        <div class="column-bay-tag-pill" style="font-size: 10px; background: rgba(15,23,42,0.8);">
          Vị trí: Tầng 1 (Chân kệ)
        </div>
      </div>
    `;
  }

  container.innerHTML = html;
}

function renderOutStations(stations, stockCount, capacity) {
  const container = document.getElementById("stations-out-container");
  const invOutCount = document.getElementById("inv-out-count");
  if (!container) return;

  if (invOutCount && stockCount !== undefined) {
    invOutCount.textContent = `${stockCount} / ${capacity || 9} Kiện`;
  }

  const sig = `${stockCount}:${JSON.stringify(stations)}`;
  if (sig === lastOutStationsSig) return;
  lastOutStationsSig = sig;

  let html = "";
  for (const [stKey, stInfo] of Object.entries(stations)) {
    html += `
      <div class="station-card">
        <div class="station-header">
          <span class="station-title">📦 ${stInfo.name}</span>
          <span class="station-tag-info" style="font-size:11px; color:#94a3b8;">3 Khay Xuất</span>
        </div>
        <div class="slots-row">
    `;

    for (const [tagId, slot] of Object.entries(stInfo.slots)) {
      const isOcc = slot.occupied;
      const occClass = isOcc ? "occupied ke-out" : "empty";
      const statusText = isOcc ? "CÓ HÀNG" : "TRỐNG";
      const itemText = isOcc ? (slot.item || "OUT_PKG") : "Sẵn sàng";

      html += `
        <div class="station-slot ${occClass}" onclick="toggleSlot('${stKey}', ${tagId})" title="Click để đảo trạng thái Có hàng / Trống">
          <div style="font-weight:700; margin-bottom:3px;">Khay ${slot.col}</div>
          <div style="font-family:var(--font-mono); font-size:10px; color:#38bdf8; margin-bottom:4px;">Tag #${tagId}</div>
          <div style="font-size:18px; margin-bottom:4px;">${isOcc ? "📦" : "▫️"}</div>
          <div class="slot-state-badge" style="font-size:9.5px; padding:2px 6px;">${statusText}</div>
        </div>
      `;
    }

    html += `
        </div>
      </div>
    `;
  }

  container.innerHTML = html;
}

async function toggleSlot(rackKey, tagId) {
  try {
    const res = await fetch("/api/racks/toggle_slot", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ rack: rackKey, tag_id: parseInt(tagId) }),
    });
    const d = await res.json();
    if (d.success) {
      fetchSummary();
    }
  } catch (err) {
    console.error("Lỗi toggle slot:", err);
  }
}

function renderNotifications(notifications) {
  const inList = document.getElementById("in-notify-list");
  if (inList) {
    if (notifications.length > 0) {
      inList.innerHTML = notifications.slice(0, 5).map(n => `
        <li><span class="log-time">${n.time}</span> ${n.msg}</li>
      `).join("");
    }
  }
}

// ── 8. ĐIỀU KHIỂN CÁNH TAY V3 & HỘP HÀNG ARUCO TRÊN WEB ──────────────────────
function drawArucoBoxes() {
  if (!ctx || !Array.isArray(liveBoxesList) || liveBoxesList.length === 0) return;
  const scale = viewTransform.scale || 1.0;
  const invScale = 1.0 / scale;
  const res = mapMeta.resolution || 0.03;
  const isDark = isDarkThemeActive();
  const bw = Math.min(20 * invScale, 0.165 / res);
  const bh = Math.min(13.5 * invScale, 0.125 / res);

  // Gom các kiện hàng theo ô kệ (để biết cột nào có 2 tầng xếp chồng T1+T2) và căn chính giữa ô đã xoay
  const slotGroups = new Map();
  const freeBoxes = [];
  for (const b of liveBoxesList) {
    if (b.x === undefined || b.y === undefined) continue;
    if (!b.held && b.shelf_tag_id !== undefined && b.shelf_tag_id !== null) {
      const k = String(b.shelf_tag_id);
      if (!slotGroups.has(k)) slotGroups.set(k, []);
      slotGroups.get(k).push(b);
    } else {
      freeBoxes.push(b);
    }
  }

  const drawSingleCrate = (px, py, b, stackOffset = 0, stackCount = 1) => {
    const isSelected = Number(selectedBoxId) === Number(b.aruco_id);
    const isHeld = Boolean(b.held);
    ctx.save();
    ctx.translate(px, py);
    if (viewTransform.rotDeg) ctx.rotate((-(viewTransform.rotDeg) * Math.PI) / 180);

    // Nếu 2 kiện xếp chồng T1+T2 ở cùng 1 cột, dịch nhẹ tầng dưới tạo chiều sâu 2 lớp gọn gàng
    if (stackCount > 1) {
      const shift = stackOffset === 0 ? -1.4 * invScale : 1.4 * invScale;
      ctx.translate(shift, -shift);
    }

    drawRoundedRectPath(ctx, -bw / 2, -bh / 2, bw, bh, Math.min(3 * invScale, bh * 0.25));
    ctx.fillStyle = isHeld
      ? "#0891b2"
      : (isSelected ? "#e11d48" : (stackCount > 1 && stackOffset === 0
          ? (isDark ? "#92400e" : "#d97706")
          : (isDark ? "#d97706" : "#f59e0b")));
    ctx.fill();
    ctx.strokeStyle = isSelected
      ? "#ffffff"
      : (isHeld ? "#67e8f9" : (isDark ? "#fcd34d" : "#b45309"));
    ctx.lineWidth = (isSelected ? 1.5 : 0.9) * invScale;
    ctx.stroke();

    if (bw * scale >= 13 && (stackCount === 1 || stackOffset === stackCount - 1)) {
      const fontPx = Math.min(8.2 * invScale, bh * 0.64);
      ctx.font = `700 ${fontPx.toFixed(2)}px "JetBrains Mono", monospace`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillStyle = "#ffffff";
      ctx.fillText(`${b.aruco_id}`, 0, 0.35 * invScale);
    }
    ctx.restore();
  };

  for (const [tid, list] of slotGroups.entries()) {
    list.sort((a, b) => String(a.tier || "t1").localeCompare(String(b.tier || "t1")));
    const snapped = _getShelfSlotCenterPx(tid);
    for (let i = 0; i < list.length; i++) {
      const b = list[i];
      const p = snapped || worldToMapPixel(b.x, b.y);
      drawSingleCrate(p.x, p.y, b, i, list.length);
    }
  }
  for (const b of freeBoxes) {
    const p = worldToMapPixel(b.x, b.y);
    drawSingleCrate(p.x, p.y, b, 0, 1);
  }
}

function updateArmUI() {
  const stEl = document.getElementById("stat-arm-status");
  const heldBadge = document.getElementById("arm-held-badge");
  const jointsEl = document.getElementById("arm-joints-readout");
  const armSt = robotState.arm_status || "IDLE";
  const held = robotState.attached_box || "";

  if (stEl) {
    stEl.textContent = held ? `📦 Đang giữ ${held} (${armSt})` : `🦾 ${armSt} (Tự thu khi di chuyển)`;
  }
  if (heldBadge) {
    heldBadge.textContent = held ? `Đang giữ: ${held}` : "Tay đang rỗng";
    heldBadge.style.background = held ? "rgba(34, 211, 238, 0.25)" : "";
    heldBadge.style.color = held ? "#67e8f9" : "";
  }
  if (jointsEl && Array.isArray(robotState.arm_joints) && robotState.arm_joints.length >= 5) {
    const j = robotState.arm_joints;
    jointsEl.textContent = `Khớp [elev, sh, el, gripL, gripR]: ${j[0].toFixed(3)}, ${j[1].toFixed(2)}, ${j[2].toFixed(2)}, ${j[3].toFixed(2)}, ${j[4].toFixed(2)}`;
  }
}

function renderBoxesGrid(boxes) {
  const grid = document.getElementById("aruco-boxes-grid");
  if (!grid || !Array.isArray(boxes)) return;
  const sig = `${selectedBoxId}:${JSON.stringify(boxes.map(b => [b.aruco_id, b.shelf_tag_id, b.held, b.tier]))}`;
  if (sig === lastBoxesSig) return;
  lastBoxesSig = sig;

  if (boxes.length === 0) {
    grid.innerHTML = `<div style="font-size:12px; color:#94a3b8;">Chưa có dữ liệu hộp ArUco. Bấm "🎲 Xếp Ngẫu Nhiên Hộp" để tạo.</div>`;
    return;
  }

  if (selectedBoxId === null && boxes.length > 0) {
    selectedBoxId = boxes[0].aruco_id;
  }

  grid.innerHTML = boxes.map((b) => {
    const selCls = Number(selectedBoxId) === Number(b.aruco_id) ? " selected" : "";
    const heldCls = b.held ? " held" : "";
    const tierTxt = b.tier ? ` • ${b.tier}` : "";
    const locTxt = b.held
      ? "🤖 Trên tay gắp"
      : `${b.rack || ("Tag " + b.shelf_tag_id)}${tierTxt} • #${b.shelf_tag_id ?? "?"}`;
    return `
      <button type="button" class="box-pill${selCls}${heldCls}" onclick="selectArucoBox(${b.aruco_id})" title="Hộp trơn không ArUco (gắp theo ArUco kệ Tag #${b.shelf_tag_id})">
        <div class="bp-id">📦 Kiện #${b.aruco_id}</div>
        <div class="bp-loc">${locTxt}</div>
      </button>
    `;
  }).join("");
}

function selectArucoBox(boxId) {
  selectedBoxId = Number(boxId);
  lastBoxesSig = "";
  renderBoxesGrid(liveBoxesList);
  requestRender();
  const box = liveBoxesList.find((b) => Number(b.aruco_id) === selectedBoxId);
  const hint = document.getElementById("arm-mission-status");
  if (hint && box) {
    hint.textContent = `Đã chọn Kiện #${box.aruco_id} (hộp trơn) tại ${box.col_name || ("Ô Tag #" + box.shelf_tag_id)} — gắp theo ArUco kệ.`;
  }
}

async function loadDestTagDirectory() {
  const sel = document.getElementById("select-dest-tag");
  if (!sel) return;
  try {
    const res = await fetch("/api/tags");
    if (!res.ok) return;
    const tags = await res.json();
    const entries = Object.entries(tags)
      .map(([k, v]) => [Number(k), v])
      .filter(([id]) => !Number.isNaN(id) && id !== 21)
      .sort((a, b) => a[0] - b[0]);

    sel.innerHTML = entries.map(([id, info]) => {
      const selected = id === 12 ? " selected" : "";
      return `<option value="${id}"${selected}>Đích: Tag #${id} — ${info.name || ""}</option>`;
    }).join("");
  } catch (err) {
    console.warn("Không tải được danh mục tags:", err);
  }
}

async function sendArmCmd(command) {
  try {
    const res = await fetch("/api/arm/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ command }),
    });
    const d = await res.json();
    const hint = document.getElementById("arm-mission-status");
    if (!res.ok) {
      const errTxt = d.detail || "Không thể thực hiện lệnh do xung đột trạng thái hoặc ô kệ đã đầy.";
      if (hint) hint.textContent = `⚠️ ${errTxt}`;
      alert(errTxt);
      return;
    }
    if (hint && d.message) hint.textContent = d.message;
    fetchSummary();
  } catch (err) {
    console.error("Lỗi gửi lệnh cánh tay:", err);
  }
}

async function randomizeBoxesLive() {
  const hint = document.getElementById("arm-mission-status");
  if (hint) hint.textContent = "⏳ Đang sắp xếp ngẫu nhiên 5 hộp trơn trên Kệ IN, Kệ 1 & Kệ 2...";
  try {
    const res = await fetch("/api/boxes/randomize", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ count: 5, tiers: ["t1"] }),
    });
    const d = await res.json();
    if (d.boxes) {
      liveBoxesList = d.boxes;
      lastBoxesSig = "";
      renderBoxesGrid(liveBoxesList);
      requestRender();
    }
    if (hint && d.message) hint.textContent = d.message;
  } catch (err) {
    console.error("Lỗi xếp ngẫu nhiên hộp:", err);
    if (hint) hint.textContent = "❌ Lỗi xếp ngẫu nhiên hộp ArUco.";
  }
}

async function pickSelectedBox() {
  if (selectedBoxId === null) {
    alert("Vui lòng chọn một hộp ArUco trong danh sách trước!");
    return;
  }
  const returnHome = Boolean(document.getElementById("chk-auto-return-home")?.checked);
  try {
    const res = await fetch("/api/boxes/pick", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ box_id: Number(selectedBoxId), return_home: returnHome }),
    });
    const d = await res.json();
    const hint = document.getElementById("arm-mission-status");
    if (!res.ok) {
      const errTxt = d.detail || "Không thể thực hiện lệnh do xung đột trạng thái hoặc ô kệ đã đầy.";
      if (hint) hint.textContent = `⚠️ ${errTxt}`;
      alert(errTxt);
      return;
    }
    if (hint && d.message) hint.textContent = d.message;
    fetchSummary();
  } catch (err) {
    console.error("Lỗi gắp hộp ArUco:", err);
  }
}

async function deliverSelectedBox() {
  if (selectedBoxId === null) {
    alert("Vui lòng chọn một hộp ArUco nguồn trong danh sách trước!");
    return;
  }
  const destSel = document.getElementById("select-dest-tag");
  const destTag = destSel ? Number(destSel.value) : 12;
  const returnHome = Boolean(document.getElementById("chk-auto-return-home")?.checked);
  try {
    const res = await fetch("/api/boxes/deliver", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        box_id: Number(selectedBoxId),
        dest_tag: destTag,
        return_home: returnHome,
      }),
    });
    const d = await res.json();
    const hint = document.getElementById("arm-mission-status");
    if (!res.ok) {
      const errTxt = d.detail || "Không thể thực hiện lệnh do xung đột trạng thái hoặc ô kệ đã đầy.";
      if (hint) hint.textContent = `⚠️ ${errTxt}`;
      alert(errTxt);
      return;
    }
    if (hint && d.message) hint.textContent = d.message;
    fetchSummary();
  } catch (err) {
    console.error("Lỗi giao hộp ArUco:", err);
  }
}

// ── 9. ĐIỀU KHIỂN ROBOT THẬT: LẤY & CHUYỂN HÀNG GIỮA CÁC KỆ (SCARA T1/T2) ────
// Bố cục 4 kệ thực tế: 1 Kệ IN (2×2, #0,#1), 1 Kệ Lưu Kho (2×2, #3,#4), 2 Kệ OUT (1×1, #12 và #15)
let realShelvesCatalog = {
  ke_in: {
    label: "KỆ IN",
    tiers: 2,
    cols_count: 2,
    cols: {
      "1": { tag_id: 0, x: 1.088, y: 0.40, yaw_deg: -90 },
      "2": { tag_id: 1, x: 1.252, y: 0.40, yaw_deg: -90 },
    },
  },
  ke_1: {
    label: "KỆ LƯU KHO",
    tiers: 2,
    cols_count: 2,
    cols: {
      "1": { tag_id: 3, x: 4.288, y: 0.00, yaw_deg: -90 },
      "2": { tag_id: 4, x: 4.452, y: 0.00, yaw_deg: -90 },
    },
  },
  ke_out_1: {
    label: "KỆ OUT 1",
    tiers: 1,
    cols_count: 1,
    cols: {
      "1": { tag_id: 12, x: 2.05, y: 0.78, yaw_deg: 90 },
    },
  },
  ke_out_2: {
    label: "KỆ OUT 2",
    tiers: 1,
    cols_count: 1,
    cols: {
      "1": { tag_id: 15, x: 5.10, y: 0.86, yaw_deg: 0 },
    },
  },
};

function _syncShelfColTierSelects(shelfKey, colEl, tierEl, disabledAll = false) {
  if (!colEl || !tierEl) return;
  if (disabledAll) {
    colEl.disabled = true;
    tierEl.disabled = true;
    return;
  }
  const info = realShelvesCatalog[shelfKey];
  const nCols = Number(info?.cols_count || Object.keys(info?.cols || {}).length || 2);
  const nTiers = Number(info?.tiers || (shelfKey.startsWith("ke_out") ? 1 : 2));

  const prevCol = Number(colEl.value || 1);
  if (nCols <= 1) {
    colEl.innerHTML = `<option value="1" selected>Ô 1 (1 mã)</option>`;
    colEl.value = "1";
    colEl.disabled = true;
  } else {
    colEl.innerHTML = Array.from({ length: nCols }, (_, i) => {
      const c = i + 1;
      const tid = info?.cols?.[String(c)]?.tag_id;
      const tagTxt = tid !== undefined ? ` (#${tid})` : "";
      return `<option value="${c}">Cột ${c}${tagTxt}</option>`;
    }).join("");
    colEl.value = String(Math.min(nCols, Math.max(1, prevCol)));
    colEl.disabled = false;
  }

  const prevTier = Number(tierEl.value || 1);
  if (nTiers <= 1) {
    tierEl.innerHTML = `<option value="1" selected>Tầng 1 (T1)</option>`;
    tierEl.value = "1";
    tierEl.disabled = true;
  } else {
    tierEl.innerHTML = `
      <option value="1">Tầng 1 (T1)</option>
      <option value="2">Tầng 2 (T2)</option>
    `;
    tierEl.value = String(Math.min(nTiers, Math.max(1, prevTier)));
    tierEl.disabled = false;
  }
}

async function loadRealShelvesCatalog() {
  try {
    const res = await fetch("/api/scara/state");
    if (!res.ok) return;
    const d = await res.json();
    if (d.real_shelves && Object.keys(d.real_shelves).length > 0) {
      realShelvesCatalog = d.real_shelves;
    }
    if (d.scara) updateScaraHwBadgeUI(d.scara);
    if (d.real_pick) updateRealPickStatusUI(d.real_pick, false);
    updateRealPickCoordsUI();
  } catch (err) {
    console.warn("Không tải được tọa độ kệ thực tế:", err);
  }
}

function updateRealPickCoordsUI() {
  const srcShelf = document.getElementById("rp-src-shelf")?.value || "ke_in";
  const srcColEl = document.getElementById("rp-src-col");
  const srcTierEl = document.getElementById("rp-src-tier");
  const dstShelf = document.getElementById("rp-dst-shelf")?.value || "ke_1";
  const dstColEl = document.getElementById("rp-dst-col");
  const dstTierEl = document.getElementById("rp-dst-tier");
  const srcCoordEl = document.getElementById("rp-src-coord");
  const dstCoordEl = document.getElementById("rp-dst-coord");
  const startBtn = document.getElementById("btn-rp-start");

  _syncShelfColTierSelects(srcShelf, srcColEl, srcTierEl, false);
  const srcCol = srcColEl?.value || "1";

  const onlyPick = dstShelf === "none" || dstShelf === "home";
  _syncShelfColTierSelects(dstShelf, dstColEl, dstTierEl, onlyPick);
  const dstCol = dstColEl?.value || "1";

  const sInfo = realShelvesCatalog[srcShelf]?.cols?.[String(srcCol)];
  if (srcCoordEl && sInfo) {
    const degStr = sInfo.yaw_deg > 0 ? `+${sInfo.yaw_deg}°` : `${sInfo.yaw_deg}°`;
    srcCoordEl.textContent = `📍 (${Number(sInfo.x).toFixed(2)}, ${Number(sInfo.y).toFixed(2)}, ${degStr}) • #${sInfo.tag_id}`;
  }

  if (dstCoordEl) {
    if (onlyPick) {
      dstCoordEl.textContent = "🏠 HOME (0.00, 0.00, 0°)";
    } else {
      const dInfo = realShelvesCatalog[dstShelf]?.cols?.[String(dstCol)];
      if (dInfo) {
        const degStr = dInfo.yaw_deg > 0 ? `+${dInfo.yaw_deg}°` : `${dInfo.yaw_deg}°`;
        dstCoordEl.textContent = `📍 (${Number(dInfo.x).toFixed(2)}, ${Number(dInfo.y).toFixed(2)}, ${degStr}) • #${dInfo.tag_id}`;
      }
    }
  }

  if (startBtn && !startBtn.disabled) {
    startBtn.textContent = onlyPick ? "🚀 Chạy Lấy Hàng → Về HOME" : "🚀 Chạy Lấy & Chuyển Hàng";
  }
}

function swapRealPickShelves() {
  const srcS = document.getElementById("rp-src-shelf");
  const srcC = document.getElementById("rp-src-col");
  const srcT = document.getElementById("rp-src-tier");
  const dstS = document.getElementById("rp-dst-shelf");
  const dstC = document.getElementById("rp-dst-col");
  const dstT = document.getElementById("rp-dst-tier");
  if (!srcS || !dstS) return;
  if (dstS.value === "none" || dstS.value === "home") return;

  const oldSrcS = srcS.value, oldSrcC = srcC?.value || "1", oldSrcT = srcT?.value || "1";
  const oldDstS = dstS.value, oldDstC = dstC?.value || "1", oldDstT = dstT?.value || "1";

  srcS.value = oldDstS;
  dstS.value = oldSrcS;
  updateRealPickCoordsUI();

  if (srcC && !srcC.disabled) srcC.value = String(Math.min(srcC.options.length, Number(oldDstC) || 1));
  if (srcT && !srcT.disabled) srcT.value = String(Math.min(srcT.options.length, Number(oldDstT) || 1));
  if (dstC && !dstC.disabled) dstC.value = String(Math.min(dstC.options.length, Number(oldSrcC) || 1));
  if (dstT && !dstT.disabled) dstT.value = String(Math.min(dstT.options.length, Number(oldSrcT) || 1));
  updateRealPickCoordsUI();
}

function updateScaraHwBadgeUI(scara) {
  const badge = document.getElementById("scara-hw-badge");
  const txt = document.getElementById("scara-hw-text");
  const datnEl = document.getElementById("rp-datn-coords");
  if (datnEl && scara && scara.datn_ino) {
    const c = scara.datn_ino;
    const z2Txt = c.t2_uses_zmax
      ? `Z-MAX${c.z_t2_mm ? ` (${Number(c.z_t2_mm).toFixed(1)}mm)` : ` (max ${Number(c.z_max_travel_mm || 1500).toFixed(0)}mm)`}`
      : `Z=${Number(c.z_t2_mm || 0).toFixed(1)}mm`;
    datnEl.textContent = `📐 Tọa độ ${c.source || "datn.ino"} — T1: X=${Number(c.gap_x_deg).toFixed(2)}° Y=${Number(c.gap_y_deg).toFixed(2)}° Z=${Number(c.z_t1_mm).toFixed(1)}mm (+${Number(c.nhac_mm).toFixed(1)}mm) | T2: X=${Number(c.gap_x_deg).toFixed(2)}° Y=${Number(c.gap_y_deg).toFixed(2)}° ${z2Txt}`;
  }
  if (!badge || !txt || !scara) return;

  const online = Boolean(scara.node_online && scara.connected);
  const busy = Boolean(scara.is_homing || scara.is_picking || scara.is_moving);
  const h = scara.homed || {};
  const allHomed = Boolean(h.x && h.y && h.z);
  const pos = scara.pos_deg_mm || {};
  const lim = scara.limits || {};
  const st = String(scara.status || "DISCONNECTED");

  const allowVirt = Boolean(document.getElementById("rp-allow-virtual")?.checked ?? true);
  if (!scara.node_online) {
    badge.className = allowVirt ? "scara-hw-badge busy" : "scara-hw-badge offline";
    txt.textContent = allowVirt ? "SCARA: Chế độ test ảo (sẵn sàng test)" : "SCARA Node: Chưa chạy";
    return;
  }
  if (!online) {
    badge.className = allowVirt ? "scara-hw-badge busy" : "scara-hw-badge offline";
    txt.textContent = allowVirt
      ? `Mega 2560 chưa cắm • Test ảo sẵn sàng`
      : `Mega 2560: Chưa kết nối USB (${scara.port || "auto"})`;
    return;
  }
  if (busy) {
    badge.className = "scara-hw-badge busy";
    txt.textContent = `Mega 2560: ${st} • X:${Number(pos.x || 0).toFixed(0)}° Y:${Number(pos.y || 0).toFixed(0)}° Z:${Number(pos.z || 0).toFixed(0)}mm`;
    return;
  }
  badge.className = "scara-hw-badge online";
  const homeTag = allHomed ? "Đã HOME" : "Chưa HOME";
  const holdTag = scara.holding_box ? " • 📦 Đang giữ hàng" : "";
  txt.textContent = `Mega 2560 (${homeTag}): X:${Number(pos.x || 0).toFixed(0)}° Y:${Number(pos.y || 0).toFixed(0)}° Z:${Number(pos.z || 0).toFixed(0)}mm | LIM:${lim.x || 0}${lim.y || 0}${lim.z || 0}${lim.zmax || 0}${holdTag}`;
}

function updateRealPickStatusUI(data, updateGoal = true) {
  if (!data) return;
  const stEl = document.getElementById("real-pick-status");
  if (stEl && data.text) {
    stEl.textContent = data.text;
  }
  const detailEl = document.getElementById("wf-status-detail");
  if (detailEl && data.text) {
    detailEl.textContent = data.text;
  }
  const btnStart = document.getElementById("btn-rp-start");
  if (btnStart) {
    btnStart.disabled = Boolean(data.running);
    if (!data.running) {
      updateRealPickCoordsUI();
    } else {
      btnStart.textContent = "⏳ Đang thực hiện...";
    }
  }
  if (updateGoal) {
    if (data.goal && typeof data.goal.x === "number") {
      currentGoal = { x: data.goal.x, y: data.goal.y };
      requestRender();
    } else if (data.running === false && data.goal === null) {
      clearAllMapPaths();
      requestRender();
    }
  }
}

async function startRealPickTransfer() {
  const srcShelf = document.getElementById("rp-src-shelf")?.value || "ke_in";
  const srcCol = Number(document.getElementById("rp-src-col")?.value || 1);
  const srcTier = Number(document.getElementById("rp-src-tier")?.value || 1);
  const dstShelf = document.getElementById("rp-dst-shelf")?.value || "ke_1";
  const dstCol = Number(document.getElementById("rp-dst-col")?.value || 1);
  const dstTier = Number(document.getElementById("rp-dst-tier")?.value || 1);
  const returnHome = Boolean(document.getElementById("rp-return-home")?.checked);
  const skipNav = Boolean(document.getElementById("rp-skip-nav")?.checked);
  const allowVirtualArm = Boolean(document.getElementById("rp-allow-virtual")?.checked ?? true);
  const useArucoAlign = Boolean(document.getElementById("rp-use-aruco")?.checked ?? true);
  const alignEl = document.getElementById("rp-align-cm");
  const alignCmRaw = Number(alignEl?.value);
  const alignDistanceCm = Number.isFinite(alignCmRaw) ? Math.max(15, Math.min(40, alignCmRaw)) : 20.0;
  if (alignEl && Number(alignEl.value) !== alignDistanceCm) {
    alignEl.value = String(alignDistanceCm);
  }
  const approachEl = document.getElementById("rp-approach-cm");
  const approachCmRaw = Number(approachEl?.value);
  const approachCm = Number.isFinite(approachCmRaw) ? Math.max(0, Math.min(25, approachCmRaw)) : 10.0;
  if (approachEl && Number(approachEl.value) !== approachCm) {
    approachEl.value = String(approachCm);
  }
  try {
    localStorage.setItem("agv_rp_align_cm_v2", String(alignDistanceCm));
    localStorage.setItem("agv_rp_approach_cm_v2", String(approachCm));
    localStorage.setItem("agv_rp_use_aruco", useArucoAlign ? "1" : "0");
  } catch (_) {}

  const stEl = document.getElementById("real-pick-status");
  if (stEl) stEl.textContent = "⏳ Đang gửi lệnh lấy & chuyển hàng robot thật...";

  try {
    const res = await fetch("/api/real_pick/transfer", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        src_shelf: srcShelf,
        src_col: srcCol,
        src_tier: srcTier,
        dst_shelf: dstShelf,
        dst_col: dstCol,
        dst_tier: dstTier,
        approach_cm: approachCm,
        return_home: returnHome,
        skip_nav: skipNav,
        allow_virtual_arm: allowVirtualArm,
        use_aruco_align: useArucoAlign,
        align_distance_cm: alignDistanceCm,
      }),
    });
    const d = await res.json();
    if (!res.ok) {
      const errTxt = d.detail || "Không thể khởi chạy lệnh lấy/chuyển hàng.";
      if (stEl) stEl.textContent = `⚠️ ${errTxt}`;
      return;
    }
    if (d.src && !skipNav) {
      currentGoal = { x: d.src.x, y: d.src.y };
      requestRender();
    }
    if (stEl && d.message) stEl.textContent = d.message;
  } catch (err) {
    console.error("Lỗi startRealPickTransfer:", err);
    if (stEl) stEl.textContent = "❌ Lỗi kết nối tới máy chủ Web.";
  }
}

async function saveShelfPoseFromRobot(which) {
  const isSrc = which === "src";
  const shelfKey = document.getElementById(isSrc ? "rp-src-shelf" : "rp-dst-shelf")?.value || "";
  const col = Number(document.getElementById(isSrc ? "rp-src-col" : "rp-dst-col")?.value || 1);
  if (!shelfKey || shelfKey === "none" || shelfKey === "home") {
    alert("Vui lòng chọn 1 kệ cụ thể (Kệ IN / Lưu Kho / OUT 1 / OUT 2) để lưu tọa độ!");
    return;
  }
  const stEl = document.getElementById("real-pick-status");
  if (stEl) stEl.textContent = `⏳ Đang lưu tọa độ ${shelfKey} (Cột ${col}) theo vị trí xe hiện tại...`;
  try {
    const res = await fetch("/api/real_pick/save_shelf_pose", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ shelf_key: shelfKey, col }),
    });
    const d = await res.json();
    if (!res.ok) {
      if (stEl) stEl.textContent = `⚠️ ${d.detail || "Không lưu được tọa độ kệ."}`;
      return;
    }
    if (d.real_shelves) realShelvesCatalog = d.real_shelves;
    if (d.layout) {
      mapLayout = d.layout;
      requestRender();
    }
    updateRealPickCoordsUI();
    if (stEl && d.message) stEl.textContent = d.message;
  } catch (err) {
    console.error("Lỗi saveShelfPoseFromRobot:", err);
    if (stEl) stEl.textContent = "❌ Lỗi kết nối khi lưu tọa độ kệ.";
  }
}

async function runScaraQuickAction(action) {
  const allowVirtualArm = Boolean(document.getElementById("rp-allow-virtual")?.checked ?? true);
  const stEl = document.getElementById("real-pick-status");
  if (stEl) stEl.textContent = `⏳ Đang chạy lệnh tay SCARA '${action}'...`;
  try {
    const res = await fetch("/api/scara/action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action, allow_virtual_arm: allowVirtualArm }),
    });
    const d = await res.json();
    if (!res.ok) {
      if (stEl) stEl.textContent = `⚠️ ${d.detail || "Không thực hiện được lệnh SCARA."}`;
      return;
    }
    if (stEl && d.message) stEl.textContent = d.message;
  } catch (err) {
    console.error("Lỗi runScaraQuickAction:", err);
    if (stEl) stEl.textContent = "❌ Lỗi kết nối tới máy chủ Web.";
  }
}

async function stopRealPick() {
  const stEl = document.getElementById("real-pick-status");
  const detailEl = document.getElementById("wf-status-detail");
  try {
    const res = await fetch("/api/real_pick/stop", { method: "POST" });
    const d = await res.json();
    clearAllMapPaths();
    requestRender();
    if (stEl && d.message) stEl.textContent = d.message;
    if (detailEl && d.message) detailEl.textContent = d.message;
    if (typeof showMapResetToast === "function" && d.message) {
      showMapResetToast(d.message, false);
    }
    updateRealPickCoordsUI();
  } catch (err) {
    console.error("Lỗi stopRealPick:", err);
  }
}

document.addEventListener("DOMContentLoaded", () => {
  try {
    const savedTheme = localStorage.getItem("agv_ui_theme");
    if (savedTheme === "dark" || savedTheme === "light") {
      applyUiTheme(savedTheme, false);
    }
    const aEl = document.getElementById("rp-align-cm");
    const pEl = document.getElementById("rp-approach-cm");
    const uEl = document.getElementById("rp-use-aruco");
    const savedA = Number(localStorage.getItem("agv_rp_align_cm_v2"));
    if (aEl && Number.isFinite(savedA) && savedA >= 15 && savedA <= 40) aEl.value = String(savedA);
    const savedP = Number(localStorage.getItem("agv_rp_approach_cm_v2"));
    if (pEl && Number.isFinite(savedP) && savedP >= 0 && savedP <= 25) pEl.value = String(savedP);
    const savedU = localStorage.getItem("agv_rp_use_aruco");
    if (uEl && (savedU === "0" || savedU === "1")) uEl.checked = (savedU === "1");
    aEl?.addEventListener("change", () => {
      const v = Math.max(15, Math.min(40, Number(aEl.value) || 20));
      aEl.value = String(v);
      try { localStorage.setItem("agv_rp_align_cm_v2", String(v)); } catch (_) {}
    });
    pEl?.addEventListener("change", () => {
      const v = Math.max(0, Math.min(25, Number(pEl.value) || 10));
      pEl.value = String(v);
      try { localStorage.setItem("agv_rp_approach_cm_v2", String(v)); } catch (_) {}
    });
    uEl?.addEventListener("change", () => {
      try { localStorage.setItem("agv_rp_use_aruco", uEl.checked ? "1" : "0"); } catch (_) {}
    });
  } catch (_) {}
  updateRealPickCoordsUI();
  loadRealShelvesCatalog();
});
