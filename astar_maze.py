from pyamaze import maze, agent, COLOR, textLabel
from queue import PriorityQueue

# Heuristic function (Manhattan distance)
def h(cell1, cell2):
    x1, y1 = cell1
    x2, y2 = cell2
    return abs(x1 - x2) + abs(y1 - y2)

def aStar(m, start=None):
    if start is None:
        start = (m.rows, m.cols)

    open_set = PriorityQueue()
    open_set.put((h(start, m._goal), h(start, m._goal), start))

    aPath = {}
    g_score = {cell: float("inf") for cell in m.grid}
    g_score[start] = 0

    f_score = {cell: float("inf") for cell in m.grid}
    f_score[start] = h(start, m._goal)

    searchPath = [start]

    while not open_set.empty():
        currCell = open_set.get()[2]
        searchPath.append(currCell)

        if currCell == m._goal:
            break

        for d in 'ESNW':
            if m.maze_map[currCell][d]:
                if d == 'E':
                    childCell = (currCell[0], currCell[1] + 1)
                elif d == 'W':
                    childCell = (currCell[0], currCell[1] - 1)
                elif d == 'N':
                    childCell = (currCell[0] - 1, currCell[1])
                elif d == 'S':
                    childCell = (currCell[0] + 1, currCell[1])

                temp_g = g_score[currCell] + 1
                temp_f = temp_g + h(childCell, m._goal)

                if temp_f < f_score[childCell]:
                    aPath[childCell] = currCell
                    g_score[childCell] = temp_g
                    f_score[childCell] = temp_f
                    open_set.put((temp_f, h(childCell, m._goal), childCell))

    # Reconstruct path
    fwdPath = {}
    cell = m._goal
    while cell != start:
        fwdPath[aPath[cell]] = cell
        cell = aPath[cell]

    return searchPath, aPath, fwdPath


# Main program
if __name__ == '__main__':
    m = maze(5, 5)
    m.CreateMaze()

    searchPath, aPath, fwdPath = aStar(m)

    a = agent(m, footprints=True, color=COLOR.blue)
    b = agent(m, footprints=True, color=COLOR.red)

    m.tracePath({a: searchPath})
    m.tracePath({b: fwdPath})

    textLabel(m, 'A* Path Length', len(fwdPath) + 1)
    textLabel(m, 'Search Cells', len(searchPath))

    m.run()
