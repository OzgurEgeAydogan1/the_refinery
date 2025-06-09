from src.get_map import get_map
from src.generate_random_delivery_points import generate_random_delivery_points
from src.route_planning import find_shortest_route_visiting_all, find_hub_and_spoke_routes
from src.visualise_map import visualize_clusters
from src.animate_route import animate_tsp_route, animate_hns_route, animate_hybrid_route
from src.hybrid_route_planning import find_best_hybrid_route
from src.time_estimation import estimate_route_time as estimate_route_time

import matplotlib.pyplot as plt

latitude = 35.60609690772118
longitude = 139.73232924782576
distance = 1000
num_packages = 15
graph = get_map(latitude, longitude, distance=distance, network_type="drive")

animate = True
save_animation = True
visualise = False
fps = 10.
sim_t_scale = 60.0

van_speed = 30
van_stop_time = 60*3

robot_speed = 20
robot_stop_time = 60*0.5
robot_packages_per_route = 1
num_robots_per_van = 4
num_robots_parallel = 4

if graph:
    delivery_points = generate_random_delivery_points(graph, num_points=num_packages)

    tsp_route = find_shortest_route_visiting_all(graph, delivery_points, latitude, longitude)
    hns_routes = find_hub_and_spoke_routes(graph, delivery_points, latitude, longitude, stops_per_route=robot_packages_per_route)
    # hns_route_agg = []
    # for route in hns_routes:
    #     hns_route_agg.extend(route)

    van_route, robot_routes = find_best_hybrid_route(
        graph, delivery_points, latitude, longitude, max_distance=100,
        num_robots=num_robots_per_van, packages_per_robot=robot_packages_per_route)

    if not animate:
        van_time = estimate_route_time(graph, tsp_route, max_speed=van_speed, stop_time=van_stop_time)
        robot_time = estimate_route_time(graph, hns_route_agg, max_speed=robot_speed, stop_time=robot_stop_time)

        hybrid_time = estimate_route_time(graph, van_route, max_speed=van_speed, stop_time=van_stop_time)
        for group in robot_routes:
            max_time = 0
            for route in group:
                max_time = max(estimate_route_time(graph, route, max_speed=robot_speed, stop_time=robot_stop_time, verbose=False), max_time)
            # Robot stop time is not added to the start and end - it's part of the van stop time
            print(f"Robot route time: {max_time:.2f} seconds")
            hybrid_time += max_time
            hybrid_time -= 2*robot_stop_time

        print(f"Estimated time for van route: {van_time:.2f} seconds")
        print(f"Estimated time for robot route: {robot_time:.2f} seconds")
        print(f"Estimated time for hybrid approach ({num_robots_per_van} robots): {hybrid_time:.2f} seconds")
        print(f"Number of robots to match van time: {robot_time / van_time:.2f}")

    if animate:
        fig1, ax1 = plt.subplots(figsize=(10, 8))
        ax1.set_title("Standard Truck Delivery")
        ax1.set_xlabel("Longitude")
        ax1.set_ylabel("Latitude")
        fig2, ax2 = plt.subplots(figsize=(10, 8))
        ax2.set_title("Multi-Robot Delivery")
        ax2.set_xlabel("Longitude")
        ax2.set_ylabel("Latitude")
        fig3, ax3 = plt.subplots(figsize=(10, 8))
        ax3.set_title("Hybrid Delivery (Van + Robots)")
        ax3.set_xlabel("Longitude")
        ax3.set_ylabel("Latitude")
        # print("Generating TSP route animation...")
        # ani_tsp = animate_tsp_route(graph, tsp_route, van_speed, ax1, fps=fps, sim_dt=sim_t_scale, stop_duration=van_stop_time)
        # print("Generating HNS route animation...")
        # ani_hns = animate_hns_route(graph, hns_routes, num_robots_parallel, robot_speed, ax2, fps=fps, sim_dt=sim_t_scale, stop_duration=robot_stop_time)
        print("Generating Hybrid route animation...")
        ani_hybrid = animate_hybrid_route(graph, van_route, robot_routes, num_robots_per_van, van_speed, robot_speed, ax3, fps=fps, sim_dt=sim_t_scale, van_stop_duration=van_stop_time, robot_stop_duration=robot_stop_time)
        if save_animation:
            # print("Saving TSP animation...")
            # ani_tsp.save(f"tsp_route_animation_np_{num_packages}_vs_{van_speed}_vst_{van_stop_time}.mp4", writer="ffmpeg", fps=fps)
            # print("Saving HNS animation...")
            # ani_hns.save(f"hns_route_animation_np_{num_packages}_nr_{num_robots_parallel}_rs_{robot_speed}_rst_{robot_stop_time}_ppr_{robot_packages_per_route}.mp4", writer="ffmpeg", fps=fps)
            print("Saving Hybrid animation...")
            ani_hybrid.save(f"hybrid_route_animation_np_{num_packages}_nr_{num_robots_per_van}_vs_{van_speed}_vst_{van_stop_time}_rs_{robot_speed}_rst_{robot_stop_time}_ppr_{robot_packages_per_route}.mp4", writer="ffmpeg", fps=fps)
            print("Animation savings complete.")
        else:
            print("Displaying animation...")
            plt.show()
    # elif visualise:
    #     visualize_clusters(graph, van_route, robot_routes)
