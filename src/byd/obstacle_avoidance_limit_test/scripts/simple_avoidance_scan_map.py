"""Build the straight three-lane planning-simulator fixture in the batch directory."""

from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


def create_three_lane_map(directory: Path) -> Path:
    from pyproj import Transformer
    from pyproj.enums import TransformDirection

    directory.mkdir()
    latitude, longitude, altitude = 26.9586952, 112.6309543, 71.52
    transform = Transformer.from_pipeline(
        f'+proj=pipeline +step +proj=cart +ellps=WGS84 '
        f'+step +proj=topocentric +ellps=WGS84 +lat_0={latitude} '
        f'+lon_0={longitude} +h_0={altitude}'
    )
    osm = ET.Element('osm', version='0.6', generator='simple_avoidance_scan')

    def tag(element, key, value):
        ET.SubElement(element, 'tag', k=key, v=str(value))

    bounds = [-6.75, -2.25, 2.25, 6.75]
    offsets = bounds + [-4.5, 0.0, 4.5]
    # Use a single lanelet per lane, with sufficient coverage for the complete maneuver.
    for i, y in enumerate(offsets):
        for j, x in enumerate(range(0, 241, 5)):
            lon, lat, ele = transform.transform(x, y, 0.0, direction=TransformDirection.INVERSE)
            node = ET.SubElement(osm, 'node', id=str(1 + i*100 + j),
                                 lat=f'{lat:.12f}', lon=f'{lon:.12f}', version='1')
            for key, value in (('local_x', x), ('local_y', y), ('ele', ele)):
                tag(node, key, value)
    for i, _ in enumerate(offsets):
        way = ET.SubElement(osm, 'way', id=str(1000+i), version='1')
        for j in range(49):
            ET.SubElement(way, 'nd', ref=str(1+i*100+j))
        if i < len(bounds):
            tag(way, 'type', 'line_thin')
            tag(way, 'subtype', 'dashed' if i in (1, 2) else 'solid')
    for i in range(3):
        lane = ET.SubElement(osm, 'relation', id=str(2000+i), version='1')
        for role, way in [('right', 1000+i), ('left', 1001+i), ('centerline', 1004+i)]:
            ET.SubElement(lane, 'member', type='way', ref=str(way), role=role)
        for key, value in [('type', 'lanelet'), ('subtype', 'road'), ('location', 'urban'),
                           ('one_way', 'yes'), ('speed_limit', '7.2')]:
            tag(lane, key, value)
    map_path = directory/'three_lane.osm'
    ET.ElementTree(osm).write(map_path, encoding='utf-8', xml_declaration=True)
    (directory/'map_projector_info.yaml').write_text(yaml.safe_dump(dict(
        projector_type='LocalCartesian', vertical_datum='WGS84',
        map_origin=dict(latitude=latitude, longitude=longitude, altitude=altitude),
    )))
    cloud = [(x, y, 0) for x in range(0, 241, 5) for y in offsets]
    (directory/'pointcloud_map.pcd').write_text(
        f'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(cloud)}\nHEIGHT 1\nPOINTS {len(cloud)}\nDATA ascii\n'
        + ''.join(f'{x} {y} {z}\n' for x, y, z in cloud)
    )
    return map_path
