from src.get_map import get_map
from src.generate_random_delivery_points import generate_random_delivery_points
from src.route_planning import find_shortest_route_visiting_all, find_hub_and_spoke_routes
from src.visualise_map import run_map_visualisation
from src.animate_route import run_animated_map_visualisation

latitude = 35.60609690772118
longitude = 139.73232924782576
distance = 1000
graph = get_map(latitude, longitude, distance=distance, network_type="drive")

animate = True
fps = 15.

if graph:
    delivery_points = generate_random_delivery_points(graph, num_points=100)

    tsp_route = find_shortest_route_visiting_all(graph, delivery_points, latitude, longitude)
    hns_routes = find_hub_and_spoke_routes(graph, delivery_points, latitude, longitude, stops_per_route=1)
    hns_route_agg = []
    for route in hns_routes:
        hns_route_agg.extend(route)

    if animate:
        run_animated_map_visualisation(graph, tsp_route=hns_route_agg, delay=1000./fps)
    else:
        run_map_visualisation(graph, delivery_points=delivery_points, tsp_route=hns_route_agg)
