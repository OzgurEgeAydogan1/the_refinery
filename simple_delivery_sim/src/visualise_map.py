import osmnx as ox
import networkx as nx
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np


def plot_background_image(graph, ax):
    """
    Plots a background image of the map using OSMnx.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        ax (matplotlib.axes.Axes): The axes on which to plot the background image.
        top_left (tuple): A tuple (latitude, longitude) representing the top-left corner of the bounding box.
        bot_right (tuple): A tuple (latitude, longitude) representing the bottom-right corner of the bounding box.
    """
    # Create a background image using OSMnx
    ox.plot_graph(
        graph,
        ax=ax,
        bgcolor='white',
        node_size=10,
        edge_color='grey',
        edge_linewidth=1,
        show=False,
        close=False,
    )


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
    plot_background_image(graph, ax)
    # ax.imshow(bg_img, extent=(top_left[1], bot_right[1], bot_right[0], top_left[0]), aspect='auto')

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
    plt.legend(loc='upper right', fontsize='small', markerscale=1.5)
    plt.grid(True)
    plt.show()
