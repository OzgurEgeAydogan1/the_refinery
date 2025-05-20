import time
import csv
from itertools import product
from src.get_map import get_map
from src.generate_random_delivery_points import generate_random_delivery_points
from src.route_planning import find_shortest_route_visiting_all, find_hub_and_spoke_routes
from src.time_estimation import estimate_route_time as estimate_route_time

latitude = 35.60609690772118
longitude = 139.73232924782576
distance = 1000
num_packages = 100
graph = get_map(latitude, longitude, distance=distance, network_type="drive")

van_speed = (20, 30, 40)
van_stop_time_mins = (1, 2, 3, 4, 5)

robot_speed = (6, 15, 20)
robot_stop_time_mins = (0.5, 1, 1.5, 2, 3)
robot_packages_per_route = (1, 2, 3, 4, 5)

# Combine all parameters into a single list of lists
all_params = [van_speed, van_stop_time_mins, robot_speed, robot_stop_time_mins, robot_packages_per_route]

if graph:
    delivery_points = generate_random_delivery_points(graph, num_points=num_packages)

    # Calculate the total number of parameter combinations
    total_combinations = len(list(product(*all_params)))
    print(f"Total parameter combinations: {total_combinations}")

    # Create a results file
    filename = f"oimachi_results_distance_{distance}_packages_{num_packages}.csv"
    with open(filename, mode="w", newline="") as file:
        writer = csv.writer(file)
        # Write the header row
        writer.writerow([
            "Van Speed (km/h)", "Van Stop Time (mins)", "Robot Speed (km/h)",
            "Robot Stop Time (mins)", "Robot Packages Per Route",
            "Van Time (seconds)", "Robot Time (seconds)"
        ])

        # Start timing
        start_time = time.time()

        # Use itertools.product to generate all combinations of parameters
        for iteration, (vs, vstm, rs, rstm, rpr) in enumerate(product(*all_params), start=1):
            # Calculate elapsed time
            elapsed_time = time.time() - start_time

            # Estimate remaining time
            avg_time_per_iteration = elapsed_time / iteration
            remaining_time = avg_time_per_iteration * (total_combinations - iteration)

            # Print progress
            print(f"Processing combination {iteration} of {total_combinations}...")
            print(f"Estimated time remaining: {remaining_time:.2f} seconds")

            van_stop_time = vstm * 60  # Convert minutes to seconds
            robot_stop_time = rstm * 60  # Convert minutes to seconds

            print(f"Van speed: {vs} km/h, Van stop time: {vstm} mins, Robot speed: {rs} km/h, Robot stop time: {rstm} mins, Robot packages per route: {rpr}")

            # Calculate routes
            tsp_route = find_shortest_route_visiting_all(graph, delivery_points, latitude, longitude)
            hns_routes = find_hub_and_spoke_routes(graph, delivery_points, latitude, longitude, stops_per_route=rpr)

            # Aggregate hub-and-spoke routes
            hns_route_agg = []
            for route in hns_routes:
                hns_route_agg.extend(route)

            # Estimate times
            van_time = estimate_route_time(graph, tsp_route, max_speed=vs, stop_time=van_stop_time)
            robot_time = estimate_route_time(graph, hns_route_agg, max_speed=rs, stop_time=robot_stop_time)

            # Write results to the file
            writer.writerow([vs, vstm, rs, rstm, rpr, van_time, robot_time])

            # Print results
            print(f"Estimated time for van route: {van_time:.2f} seconds")
            print(f"Estimated time for robot route: {robot_time:.2f} seconds")
            print(f"Number of robots to match van time: {robot_time / van_time:.2f}")
