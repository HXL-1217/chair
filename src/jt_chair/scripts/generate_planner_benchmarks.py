#!/usr/bin/env python3
"""Generate small, metric indoor maps for the chair planner experiments."""

from pathlib import Path


OUTPUT_DIR = Path(__file__).resolve().parents[1] / 'map'
RESOLUTION = 0.02
WALL_THICKNESS = 0.12
OCCUPIED = 0
FREE = 254


def paint_rectangle(grid, width, height, x0, y0, x1, y1):
    min_x = max(0, int(x0 / RESOLUTION))
    min_y = max(0, int(y0 / RESOLUTION))
    max_x = min(width, int(x1 / RESOLUTION + 0.999999))
    max_y = min(height, int(y1 / RESOLUTION + 0.999999))
    for y in range(min_y, max_y):
        grid[y][min_x:max_x] = [OCCUPIED] * (max_x - min_x)


def paint_vertical_wall(grid, width, height, x, openings):
    cursor = WALL_THICKNESS
    wall_end = height * RESOLUTION - WALL_THICKNESS
    for center, opening_width in sorted(openings):
        opening_start = center - opening_width / 2.0
        opening_end = center + opening_width / 2.0
        paint_rectangle(
            grid, width, height, x - WALL_THICKNESS / 2.0, cursor,
            x + WALL_THICKNESS / 2.0, opening_start)
        cursor = opening_end
    paint_rectangle(
        grid, width, height, x - WALL_THICKNESS / 2.0, cursor,
        x + WALL_THICKNESS / 2.0, wall_end)


def paint_horizontal_wall(grid, width, height, y, openings):
    cursor = WALL_THICKNESS
    wall_end = width * RESOLUTION - WALL_THICKNESS
    for center, opening_width in sorted(openings):
        opening_start = center - opening_width / 2.0
        opening_end = center + opening_width / 2.0
        paint_rectangle(
            grid, width, height, cursor, y - WALL_THICKNESS / 2.0,
            opening_start, y + WALL_THICKNESS / 2.0)
        cursor = opening_end
    paint_rectangle(
        grid, width, height, cursor, y - WALL_THICKNESS / 2.0,
        wall_end, y + WALL_THICKNESS / 2.0)


def make_map(name, map_width, map_height, vertical_walls, horizontal_walls):
    width = round(map_width / RESOLUTION)
    height = round(map_height / RESOLUTION)
    grid = [[FREE] * width for _ in range(height)]
    paint_rectangle(grid, width, height, 0.0, 0.0, map_width, WALL_THICKNESS)
    paint_rectangle(
        grid, width, height, 0.0, map_height - WALL_THICKNESS,
        map_width, map_height)
    paint_rectangle(grid, width, height, 0.0, 0.0, WALL_THICKNESS, map_height)
    paint_rectangle(
        grid, width, height, map_width - WALL_THICKNESS, 0.0,
        map_width, map_height)

    for x, openings in vertical_walls:
        paint_vertical_wall(grid, width, height, x, openings)
    for y, openings in horizontal_walls:
        paint_horizontal_wall(grid, width, height, y, openings)

    pgm_path = OUTPUT_DIR / f'{name}.pgm'
    with pgm_path.open('wb') as pgm:
        pgm.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        for row in reversed(grid):
            pgm.write(bytes(row))

    yaml_path = OUTPUT_DIR / f'{name}.yaml'
    yaml_path.write_text(
        f'image: {name}.pgm\n'
        f'free_thresh: 0.196\n'
        f'negate: 0\n'
        f'occupied_thresh: 0.65\n'
        f'origin: [0.0, 0.0, 0.0]\n'
        f'resolution: {RESOLUTION:.2f}\n',
        encoding='utf-8')


def write_graph(
        name, first_region, second_region, first_bounds, second_bounds,
        first_node, second_node, width):
    x0, y0, x1, y1 = first_bounds
    x2, y2, x3, y3 = second_bounds
    graph = f'''regions:
- id: {first_region}
  polygon:
  - [{x0:.2f}, {y0:.2f}]
  - [{x1:.2f}, {y0:.2f}]
  - [{x1:.2f}, {y1:.2f}]
  - [{x0:.2f}, {y1:.2f}]
- id: {second_region}
  polygon:
  - [{x2:.2f}, {y2:.2f}]
  - [{x3:.2f}, {y2:.2f}]
  - [{x3:.2f}, {y3:.2f}]
  - [{x2:.2f}, {y3:.2f}]
nodes:
- id: passage_a
  region: {first_region}
  x: {first_node[0]:.2f}
  y: {first_node[1]:.2f}
- id: passage_b
  region: {second_region}
  x: {second_node[0]:.2f}
  y: {second_node[1]:.2f}
edges:
- from: passage_a
  to: passage_b
  width: {width:.2f}
  risk: 0.0
  reverse_required: false
- from: passage_b
  to: passage_a
  width: {width:.2f}
  risk: 0.0
  reverse_required: false
'''
    (OUTPUT_DIR / f'{name}_graph.yaml').write_text(graph, encoding='utf-8')


def write_two_room_graph():
    graph = '''regions:
- id: west_room
  polygon:
  - [0.20, 0.20]
  - [5.80, 0.20]
  - [5.80, 7.80]
  - [0.20, 7.80]
- id: east_room
  polygon:
  - [6.20, 0.20]
  - [11.80, 0.20]
  - [11.80, 7.80]
  - [6.20, 7.80]
nodes:
- id: narrow_west
  region: west_room
  x: 5.40
  y: 2.00
- id: narrow_east
  region: east_room
  x: 6.60
  y: 2.00
edges:
- from: narrow_west
  to: narrow_east
  width: 0.84
  risk: 0.0
  reverse_required: false
- from: narrow_east
  to: narrow_west
  width: 0.84
  risk: 0.0
  reverse_required: false
'''
    (OUTPUT_DIR / 'benchmark_two_rooms_graph.yaml').write_text(graph, encoding='utf-8')


def write_three_room_graph():
    graph = '''regions:
- id: west_room
  polygon:
  - [0.20, 0.20]
  - [3.80, 0.20]
  - [3.80, 7.80]
  - [0.20, 7.80]
- id: center_room
  polygon:
  - [4.20, 0.20]
  - [7.80, 0.20]
  - [7.80, 7.80]
  - [4.20, 7.80]
- id: east_room
  polygon:
  - [8.20, 0.20]
  - [11.80, 0.20]
  - [11.80, 7.80]
  - [8.20, 7.80]
nodes:
- id: west_exit
  region: west_room
  x: 3.40
  y: 2.00
- id: center_entry
  region: center_room
  x: 4.60
  y: 2.00
- id: center_exit
  region: center_room
  x: 7.40
  y: 2.00
- id: east_entry
  region: east_room
  x: 8.60
  y: 2.00
edges:
- from: west_exit
  to: center_entry
  width: 0.84
  risk: 0.0
  reverse_required: false
- from: center_entry
  to: west_exit
  width: 0.84
  risk: 0.0
  reverse_required: false
- from: center_exit
  to: east_entry
  width: 0.84
  risk: 0.0
  reverse_required: false
- from: east_entry
  to: center_exit
  width: 0.84
  risk: 0.0
  reverse_required: false
'''
    (OUTPUT_DIR / 'benchmark_three_rooms_graph.yaml').write_text(graph, encoding='utf-8')


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    make_map(
        'benchmark_two_rooms', 12.0, 8.0,
        [(6.0, [(2.0, 0.84), (6.0, 1.40)])], [])
    write_two_room_graph()

    make_map(
        'benchmark_three_rooms', 12.0, 8.0,
        [(4.0, [(2.0, 0.84), (6.0, 1.40)]),
         (8.0, [(2.0, 0.84), (6.0, 1.40)])], [])
    write_three_room_graph()

    make_map(
        'benchmark_four_rooms', 12.0, 8.0,
        [(6.0, [(1.7, 0.84), (6.3, 1.40)])],
        [(4.0, [(2.5, 1.40), (9.5, 1.40)])])
    write_graph(
        'benchmark_four_rooms', 'south_west', 'south_east',
        (0.20, 0.20, 5.80, 3.80), (6.20, 0.20, 11.80, 3.80),
        (5.40, 1.70), (6.60, 1.70), 0.84)

    make_map(
        'benchmark_six_rooms', 12.0, 8.0,
        [(4.0, [(1.7, 0.84), (6.3, 1.40)]),
         (8.0, [(2.3, 1.10), (6.3, 1.40)])],
        [(4.0, [(2.0, 1.40), (6.0, 1.40), (10.0, 1.40)])])
    write_graph(
        'benchmark_six_rooms', 'south_west', 'south_center',
        (0.20, 0.20, 3.80, 3.80), (4.20, 0.20, 7.80, 3.80),
        (3.40, 1.70), (4.60, 1.70), 0.84)


if __name__ == '__main__':
    main()
