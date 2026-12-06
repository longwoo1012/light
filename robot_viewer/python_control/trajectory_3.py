from trajectory_client import HOME, run_waypoints

if __name__ == "__main__":
    run_waypoints("trajectory_3", [
        (HOME, 1.0),
        ([0.0, -0.25, 0.45, 0.9, 0.0, -0.35, 0.25], 0.8),
        ([0.0, 0.35, -0.15, -0.6, 0.0, -0.35, 0.25], 0.8),
        (HOME, 1.0),
    ], loops=3)
