// All geometry is in inches. Field origin: lower-left; +X along its 144-inch side.
// WORK IN PROGRESS: placeholder dimensions and raw-coordinate bounds, not calibration.
window.ROBOT_MAP_CONFIG = {
    // [a,b,c,d,e,f]: fieldX=a*viveX+b*viveY+c; fieldY=d*viveX+e*viveY+f.
    // Solve from at least three non-collinear paired Vive / field measurements.
    viveToField: [144/7000, 0, -144/7, 0, 60/7000, -60/7],
    // Keep this in sync with autonomous_navigate.h. IDs are y * width + x.
    navigationGrid: { width: 71, height: 71, origin: [1000, 1000], unitsPerCell: 100, blockedCells: [[30, 30], [30, 31], [30, 32]] },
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
    window.ROBOT_MAP_CONFIG.bodyLength = 10;
    window.ROBOT_MAP_CONFIG.bodyWidth = 8;
    window.ROBOT_MAP_CONFIG.bodyCenter = [-1.75, 0];
}
