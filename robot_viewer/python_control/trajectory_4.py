from trajectory_client import HOME, run_waypoints

if __name__ == "__main__":
    run_waypoints("trajectory_4", [
        (HOME, 1.0),
        ([-0.55, -0.45, 0.6, 0.25, -0.45, -0.6, 0.15], 1.1),
        ([0.55, -0.2, 0.2, 0.55, 0.45, -0.5, 0.55], 1.1),
        ([-0.55, -0.45, 0.6, 0.25, -0.45, -0.6, 0.15], 1.1),
        (HOME, 1.1),
    ], loops=2)
