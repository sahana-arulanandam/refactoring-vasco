import folium


class RouteVisualizer:

    def save_plot_html(self, ll_path, start_geocode,
                       destination_geocode,
                       filename="route_map.html"):

        m = folium.Map(location=start_geocode, zoom_start=17)
        folium.PolyLine(ll_path, color='blue', weight=4).add_to(m)
        folium.Marker(start_geocode, popup="Start", icon=folium.Icon(color='green')).add_to(m)
        folium.Marker(destination_geocode, popup="End", icon=folium.Icon(color='red')).add_to(m)

        m.save(filename)
        print("Saved route as: ", filename)