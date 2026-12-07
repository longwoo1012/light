from trajectory_client import HOME, run_waypoints

if __name__ == "__main__":
    run_waypoints("trajectory_1", [
        (HOME, 1.0),
        ([-0.7, -0.35, 0.55, 0.35, -0.35, -0.35, 0.35], 1.2),
        ([0.7, -0.35, 0.55, 0.35, 0.35, -0.35, 0.35], 1.2),
        (HOME, 1.2),
    ], loops=2)
