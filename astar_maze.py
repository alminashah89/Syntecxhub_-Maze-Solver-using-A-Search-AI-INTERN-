from pyamaze import maze, agent, textLabel
from queue import PriorityQueue


# ---------------- Heuristic Function ----------------
def h(cell1, cell2):
    """
    Manhattan Distance heuristic
    """
    x1, y1 = cell1
    x2, y2 = cell2
    return abs(x1 - x2) + abs(y1 - y2)


# ---------------- A* Search Algorithm ----------------
def aStar(m):
    start = (m.rows, m.cols)
    goal = (1, 1)

    open_set = PriorityQueue()
    open_set.put((h(start, goal), h(start, goal), start))

    g_score = {cell: float('inf') for cell in m.grid}
    g_score[start] = 0

    f_score = {cell: float('inf') for cell in m.grid}
    f_score[start] = h(start, goal)

    path = {}

    search_order = []

    while not open_set.empty():
        current = open_set.get()[2]
        search_order.append(current)

        if current == goal:
            break

        for direction in 'ESNW':
            if m.maze_map[current][direction] == True:
                if direction == 'E':
                    neighbor = (current[0], current[1] + 1)
                elif direction == 'W':
                    neighbor = (current[0], current[1] - 1)
                elif direction == 'N':
                    neighbor = (current[0] - 1, current[1])
                elif direction == 'S':
                    neighbor = (current[0] + 1, current[1])

                temp_g = g_score[current] + 1
                temp_f = temp_g + h(neighbor, goal)

                if temp_f < f_score[neighbor]:
                    g_score[neighbor] = temp_g
                    f_score[neighbor] = temp_f
                    open_set.put((temp_f, h(neighbor, goal), neighbor))
                    path[neighbor] = current

    # ---------------- Reconstruct Path ----------------
    final_path = {}
    cell = goal
    while cell != start:
        final_path[path[cell]] = cell
        cell = path[cell]

    return search_order, final_path


# ---------------- Main Program ----------------
if __name__ == '__main__':
    m = maze(10, 10)
    m.CreateMaze()

    search_path, shortest_path = aStar(m)

    # Agents
    a = agent(m, footprints=True, filled=True)
    b = agent(m, footprints=True, color='yellow')

    # Visualization
    m.tracePath({a: search_path}, delay=30)
    m.tracePath({b: shortest_path}, delay=100)

    # Labels
    textLabel(m, 'A* Search Path Length', len(shortest_path))
    textLabel(m, 'Cells Explored', len(search_path))

    m.run()
