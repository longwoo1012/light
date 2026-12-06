from trajectory_client import HOME, run_waypoints

if __name__ == "__main__":
    run_waypoints("trajectory_2", [
        (HOME, 1.0),
        ([-1.1, -0.5, 0.75, -0.3, -0.6, -0.8, 0.2], 1.5),
        ([0.0, -0.15, 0.35, 0.15, 0.0, -0.45, 0.75], 1.5),
        ([1.1, -0.5, 0.75, -0.3, 0.6, -0.8, 0.2], 1.5),
        (HOME, 1.5),
    ], loops=1)
