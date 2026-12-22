
import heapq
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

# 1. Define starting position and waypoints
start = (1, 1)

waypoints = [
    (12, 3),
    (12, 17),
    (18, 18)
]

# 2. Define obstacles
obstacles = set()

obstacle_areas = [
    (4, 4, 4, 9),
    (9, 7, 5, 8),
    (14, 2, 4, 4)
]

for x, y, width, height in obstacle_areas:
    for i in range(x, x + width):
        for j in range(y, y + height):
            obstacles.add((i, j))


# 3. Calculate estimated distance
def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# 4. Find safe path using A* algorithm
def find_path(start, goal):

    open_list = [(0, start)]
    came_from = {}
    cost = {start: 0}

    while open_list:

        _, current = heapq.heappop(open_list)

        if current == goal:
            path = []

            while current in came_from:
                path.append(current)
                current = came_from[current]

            path.append(start)
            return path[::-1]

        directions = [
            (0, 1),
            (0, -1),
            (1, 0),
            (-1, 0)
        ]

        for dx, dy in directions:

            neighbor = (
                current[0] + dx,
                current[1] + dy
            )

            # Check flight area boundaries
            if not (0 <= neighbor[0] < 20 and
                    0 <= neighbor[1] < 20):
                continue

            # Avoid obstacles
            if neighbor in obstacles:
                continue

            new_cost = cost[current] + 1

            if (neighbor not in cost or
                    new_cost < cost[neighbor]):

                cost[neighbor] = new_cost

                priority = (
                    new_cost + heuristic(neighbor, goal)
                )

                heapq.heappush(
                    open_list,
                    (priority, neighbor)
                )

                came_from[neighbor] = current

    return None


# 5. Navigate through all waypoints
full_path = []
current_position = start

for waypoint in waypoints:

    segment = find_path(current_position, waypoint)

    if segment is None:
        print("No safe path found!")
        break

    if full_path:
        full_path.extend(segment[1:])
    else:
        full_path.extend(segment)

    current_position = waypoint

else:

    print("Safe flight path successfully calculated!")
    print("Total flight steps:", len(full_path) - 1)

    # 6. Visualize the flight path
    plt.figure(figsize=(9, 8))

    # Draw obstacles
    for x, y, width, height in obstacle_areas:

        plt.gca().add_patch(
            Rectangle(
                (x, y),
                width,
                height,
                color="red",
                alpha=0.6
            )
        )

    # Extract flight coordinates
    x_path = [point[0] for point in full_path]
    y_path = [point[1] for point in full_path]

    # Draw drone path
    plt.plot(
        x_path,
        y_path,
        "b-o",
        markersize=3,
        label="Drone flight path"
    )

    # Mark starting position
    plt.scatter(
        start[0], start[1],
        color="green",
        s=120,
        label="Start"
    )

    # Mark destination
    plt.scatter(
        waypoints[-1][0],
        waypoints[-1][1],
        color="purple",
        s=120,
        label="Destination"
    )

    # Mark intermediate waypoints
    for waypoint in waypoints[:-1]:

        plt.scatter(
            waypoint[0],
            waypoint[1],
            color="orange",
            s=100
        )

    plt.title("UAV Waypoint Navigation and Obstacle Avoidance")
    plt.xlabel("X Coordinate")
    plt.ylabel("Y Coordinate")

    plt.xlim(0, 20)
    plt.ylim(0, 20)

    plt.xticks(range(20))
    plt.yticks(range(20))

    plt.grid(True)
    plt.legend()
    plt.show()
