from trajectory_client import HOME, run_waypoints

if __name__ == "__main__":
    run_waypoints("trajectory_5", [
        (HOME, 1.0),
        ([0.0, -0.55, 0.8, -0.35, 0.0, -0.75, 0.2], 1.5),
        ([0.0, -0.2, 0.35, 0.25, 0.0, -0.45, 0.7], 1.5),
        (HOME, 1.5),
    ], loops=1)
