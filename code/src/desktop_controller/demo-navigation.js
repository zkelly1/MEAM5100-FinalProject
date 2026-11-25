// Browser-only A*: mirror the firmware's four neighbors, unit costs, and Euclidean heuristic.
// Obstacles are the firmware placeholders, not the objects painted in field-map.svg.
window.planDemoPath = function (goalXY) {
    const grid = window.ROBOT_MAP_CONFIG.navigationGrid;
    const { width, height, origin, unitsPerCell } = grid;
    const startCell = [Math.floor((width - 1) / 2), Math.floor((height - 1) / 2)];
    const start = startCell.map((value, axis) => origin[axis] + value * unitsPerCell);
    const goal = goalXY.map((value, axis) => Math.floor((value - origin[axis]) / unitsPerCell));
    const cellId = ([x, y]) => y * width + x;
    const blocked = new Set(grid.blockedCells.map(cellId));
    const valid = ([x, y]) => x >= 0 && x < width && y >= 0 && y < height && !blocked.has(cellId([x, y]));
    const heuristic = ([x, y]) => Math.hypot(x - goal[0], y - goal[1]);
    const noPath = { start, path: [-2147483647] };
    if (!valid(startCell) || !valid(goal)) return noPath;

    const startID = cellId(startCell), goalID = cellId(goal);
    const ancestors = new Map();
    const gScore = new Map([[startID, 0]]);
    const frontier = [{ id: startID, g: 0, f: heuristic(startCell) }];
    while (frontier.length) {
        // Small demo grid: keep the lowest score at the end for pop().
        // On ties, prefer the larger cell ID, as the firmware's pair heap does.
        frontier.sort((a, b) => b.f - a.f || a.id - b.id);
        const current = frontier.pop();
        if (current.g !== gScore.get(current.id)) continue;
        if (current.id === goalID) {
            const path = [goalID];
            let currID = goalID;
            while (currID !== startID) {
                currID = ancestors.get(currID);
                path.push(currID);
            }
            return { start, path: path.reverse() };
        }

        const x = current.id % width, y = Math.floor(current.id / width);
        for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
            const neighbor = [x + dx, y + dy];
            if (!valid(neighbor)) continue;
            const id = cellId(neighbor), score = current.g + 1;
            if (score >= (gScore.get(id) ?? Infinity)) continue;
            ancestors.set(id, current.id);
            gScore.set(id, score);
            frontier.push({ id, g: score, f: score + heuristic(neighbor) });
        }
    }
    return noPath;
};
