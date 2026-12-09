// All geometry is in inches. Field origin: lower-left; +X along its 144-inch side.
// Four-corner planar calibration: TL (6680,2334), BL (5110,5131),
// BR (1246,5214), TR (1361,2827). Match vive_calibration.h.
window.ROBOT_MAP_CONFIG = {
    // Measured chassis positions in mm, +X forward and +Y left.
    receiverHeadingReversed: false, // Forward icon corrected after the latest field check.
    receiverFrontMm: [38, 20],
    receiverBackMm: [11, 64],
    // Row-major 3x3 homography. Divide both output coordinates by row 3.
    viveToField: [
        -0.00015777861900212388*144, -0.00008856361524252217*144, 1.2606686529102342*144,
        -0.000007166590546518172*60, -0.0003336350105029672*60, 1.7485025165834327*60,
        0.000016325691604233827, -0.00008017568238968127, 1
    ],
    // Keep this in sync with autonomous_navigate.h. IDs are y * width + x.
    navigationGrid: { width: 36, height: 36, origin: [1000, 1000], unitsPerCell: 200, blockedCells: [] },
    // Body coordinates: +X forward, +Y left. Origin is midpoint of Vive receivers.
    bodyLength: 12,
    bodyWidth: 10,
    bodyCenter: [0, 0], // [forward, left] relative to receiver midpoint
    armsPivot: [4, 0], // [forward, left] relative to receiver midpoint
    armsLength: 8
};

// Match the provisional Webots footprint only when viewing the local simulator.
if (new URLSearchParams(window.location.search).get('sim') === '1'
    && ['127.0.0.1', 'localhost'].includes(window.location.hostname)) {
    window.ROBOT_MAP_CONFIG.viveToField = [144/7000, 0, -144/7, 0, 60/7000, -60/7, 0, 0, 1];
    window.ROBOT_MAP_CONFIG.bodyLength = 10;
    window.ROBOT_MAP_CONFIG.bodyWidth = 8;
    window.ROBOT_MAP_CONFIG.bodyCenter = [-1.75, 0];
    window.ROBOT_MAP_CONFIG.receiverHeadingReversed = false;
    window.ROBOT_MAP_CONFIG.receiverFrontMm = [1, 0];
    window.ROBOT_MAP_CONFIG.receiverBackMm = [0, 0];
}

// Inputs are already projected field coordinates, not raw Vive readings.
window.ROBOT_MAP_CONFIG.robotHeading = (back, front) => {
    const c = window.ROBOT_MAP_CONFIG;
    if (Math.hypot(front[0]-back[0], front[1]-back[1]) < 1e-9) return NaN;
    const mounting = Math.atan2(c.receiverFrontMm[1]-c.receiverBackMm[1],
        c.receiverFrontMm[0]-c.receiverBackMm[0]);
    const degrees = (Math.atan2(front[1]-back[1], front[0]-back[0])-mounting)*180/Math.PI
        + (c.receiverHeadingReversed ? 180 : 0);
    return ((degrees+180)%360+360)%360-180;
};

// Shared by map rendering, goal clicks and calibration tests.
window.ROBOT_MAP_CONFIG.project = ([x, y]) => {
    const m = window.ROBOT_MAP_CONFIG.viveToField;
    const w = m[6]*x + m[7]*y + m[8];
    if (!Number.isFinite(w) || Math.abs(w) < 1e-12) return [NaN, NaN];
    return [(m[0]*x+m[1]*y+m[2])/w, (m[3]*x+m[4]*y+m[5])/w];
};
window.ROBOT_MAP_CONFIG.unproject = (x, y) => {
    const m = window.ROBOT_MAP_CONFIG.viveToField;
    // Solve the two projective equations for raw X/Y.
    const a = m[0]-x*m[6], b = m[1]-x*m[7], c = x*m[8]-m[2];
    const d = m[3]-y*m[6], e = m[4]-y*m[7], f = y*m[8]-m[5];
    const determinant = a*e-b*d;
    if (!Number.isFinite(determinant) || Math.abs(determinant) < 1e-12) return [NaN, NaN];
    return [(c*e-b*f)/determinant, (a*f-c*d)/determinant];
};
