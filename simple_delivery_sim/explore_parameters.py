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

    # Use itertools.product to generate all combinations of parameters
    for vs, vstm, rs, rstm, rpr in product(*all_params):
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

        # Print results
        print(f"Estimated time for van route: {van_time:.2f} seconds")
        print(f"Estimated time for robot route: {robot_time:.2f} seconds")
        print(f"Number of robots to match van time: {robot_time / van_time:.2f}")
