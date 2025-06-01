import osmnx as ox
import networkx as nx
import folium
import tempfile
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

from PyQt5.QtWidgets import QMainWindow, QApplication, QVBoxLayout, QWidget
from PyQt5.QtCore import QUrl
from PyQt5.QtWebEngineWidgets import QWebEngineView
import sys


class MapWindow(QMainWindow):
    def __init__(self, graph, delivery_points=None, tsp_route=None):
        super().__init__()
        self.setWindowTitle("Map Visualization")
        self.setGeometry(100, 100, 800, 600)

        map_file = self.make_tmp_file(graph, delivery_points, tsp_route)

        # Create a central widget and layout
        central_widget = QWidget()
        layout = QVBoxLayout()
        central_widget.setLayout(layout)
        self.setCentralWidget(central_widget)

        # Create a QWebEngineView to display the map
        web_view = QWebEngineView()
        web_view.load(QUrl.fromLocalFile(map_file))
        layout.addWidget(web_view)

    def make_tmp_file(self, graph, delivery_points=None, tsp_route=None):
        # Convert the graph to a GeoDataFrame
        nodes, edges = ox.graph_to_gdfs(graph)

        # Create a Folium map centered on the graph
        center = [nodes.geometry.y.mean(), nodes.geometry.x.mean()]
        folium_map = folium.Map(location=center, zoom_start=14)

        # Add edges to the map
        for _, edge in edges.iterrows():
            points = [(point[1], point[0]) for point in edge["geometry"].coords]
            folium.PolyLine(points, color="blue", weight=2.5, opacity=1).add_to(folium_map)

        # Add random points to the map
        if delivery_points:
            for lat, lon in delivery_points:
                folium.Marker(location=(lat, lon), icon=folium.Icon(color="red")).add_to(folium_map)

        # Add the route with arrows
        if tsp_route:
            for i in range(len(tsp_route) - 1):
                # Get the current and next node in the route
                current_node = tsp_route[i]
                next_node = tsp_route[i + 1]

                # Find the shortest path between the nodes
                shortest_path = nx.shortest_path(graph, source=current_node, target=next_node, weight="length")

                # Extract the coordinates of all nodes along the shortest path
                path_coords = [(graph.nodes[node]['y'], graph.nodes[node]['x']) for node in shortest_path]

                # Draw the polyline for the shortest path
                folium.PolyLine(path_coords, color="green", weight=6, opacity=0.75).add_to(folium_map)

        # Save the map to a temporary HTML file
        with tempfile.NamedTemporaryFile(suffix=".html", delete=False) as tmp_file:
            folium_map.save(tmp_file.name)
            return tmp_file.name


def run_map_visualisation(graph, delivery_points=None, tsp_route=None):
    """
    Visualizes the map using Folium and opens it in a browser window.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        delivery_points (list): A list of (latitude, longitude) tuples representing delivery points.
        tsp_route (list): A list of nodes representing the route.

    Returns:
        None
    """
    app = QApplication(sys.argv)
    window = MapWindow(graph, delivery_points=delivery_points, tsp_route=tsp_route)
    window.show()
    sys.exit(app.exec_())


def visualize_clusters(graph, group_centers, groups):
    """
    Visualizes the clusters, their points, and their centers.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        group_centers (list): A list of indices representing cluster centers.
        groups (list): A list of sets, where each set contains the indices of graph members in a cluster.
    """
    # Discard the first value of the group centers, which is the depot
    gc = group_centers[1:]
    # Convert points and centers to NumPy arrays for easier plotting
    centers_array = np.array([[graph.nodes[idx]['y'], graph.nodes[idx]['x']] for idx in gc], dtype=float)

    # Create a scatter plot
    plt.figure(figsize=(10, 8))
    colors = plt.cm.get_cmap("tab20", len(groups))  # Use a colormap with enough colors for all clusters
    ax = plt.gca()

    for i, group in enumerate(groups):
        # Extract the points in the current group
        # Remember that the groups is the _route_ so includes the start and end points
        group_points = np.array([
            (graph.nodes[route[1]]['y'], graph.nodes[route[1]]['x']) for route in group])
        plt.scatter(
            group_points[:, 1],  # Longitude
            group_points[:, 0],  # Latitude
            label=f"Cluster {i + 1}",
            s=50,
            color=colors(i),
            alpha=0.6,
        )
        # Plot the cluster center
        plt.scatter(
            centers_array[i, 1],  # Longitude
            centers_array[i, 0],  # Latitude
            s=50,
            color=colors(i),
            marker="*",
            alpha=0.6,
        )

        # Add lines from the center to each group member and back
        for route in group:
            for node in route:
                path = nx.shortest_path(graph, source=gc[i], target=node, weight="length")
                # Avoid double counting the node
                path += nx.shortest_path(graph, source=node, target=gc[i], weight="length")[1:]
                path_coords = [(graph.nodes[n]['y'], graph.nodes[n]['x']) for n in path]
                plt.plot(
                    [lon for lat, lon in path_coords],  # Longitude
                    [lat for lat, lon in path_coords],  # Latitude
                    color="red",
                    linewidth=1,
                    alpha=0.3,
                )
                # Draw arrows along the path
                for j in range(len(path_coords) - 1):
                    start = path_coords[j]
                    end = path_coords[j + 1]
                    arrow = mpatches.FancyArrowPatch(
                        (start[1], start[0]), (end[1], end[0]),
                        arrowstyle='->', color='red', mutation_scale=10, linewidth=1, alpha=0.5
                    )
                    ax.add_patch(arrow)

        furthest = 0
        avg_distance = 0
        for route in group:
            dist = nx.shortest_path_length(
                graph, source=gc[i], target=route[1], weight="length")
            avg_distance += dist / len(group)
            furthest = max(furthest, dist)
        print(f"Group: {i+1}, n: {len(group)}, avg dist: {avg_distance:0.2f} m, worst dist: {furthest:0.2f} m")

    # Also plot the van route
    for i, node in enumerate(group_centers):
        if i == len(group_centers) - 1:
            path = nx.shortest_path(graph, source=node, target=group_centers[0], weight="length")
        else:
            path = nx.shortest_path(graph, source=node, target=group_centers[i+1], weight="length")
        path_coords = [(graph.nodes[n]['y'], graph.nodes[n]['x']) for n in path]
        plt.plot(
            [lon for lat, lon in path_coords],  # Longitude
            [lat for lat, lon in path_coords],  # Latitude
            color="blue",
            linewidth=1,
            alpha=0.5,
        )
        # Draw arrows along the path
        for j in range(len(path_coords) - 1):
            start = path_coords[j]
            end = path_coords[j + 1]
            arrow = mpatches.FancyArrowPatch(
                (start[1], start[0]), (end[1], end[0]),
                arrowstyle='->', color='blue', mutation_scale=10, linewidth=1, alpha=0.5
            )
            ax.add_patch(arrow)

    # Add labels and legend
    plt.xlabel("Longitude")
    plt.ylabel("Latitude")
    plt.title("Cluster Visualization")
    plt.legend()
    plt.grid(True)
    plt.show()
