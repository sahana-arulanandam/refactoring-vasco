import osmnx as ox

type_of_network = 'all'

graph = ox.graph_from_xml("artgarage.osm")

ox.plot_graph(graph)
