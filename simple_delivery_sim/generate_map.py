from src.get_map import get_map
from src.visualise_map import run_map_visualisation
from src.generate_random_delivery_points import generate_random_delivery_points
from src.route_planning import find_shortest_route, find_shortest_route_visiting_all

latitude = 35.60609690772118
longitude = 139.73232924782576
distance = 1000
graph = get_map(latitude, longitude, distance=distance, network_type="drive")

if graph:
    delivery_points = generate_random_delivery_points(graph, num_points=100)

    tsp_route = find_shortest_route_visiting_all(graph, delivery_points, latitude, longitude)

    run_map_visualisation(graph, delivery_points=delivery_points, tsp_route=tsp_route)
