"""Draw the plan as an SVG picture. SVG is text, so no extra package is needed."""

import math

WIDTH = 900  # pixels
MARGIN = 60


def draw_plan(plan, flown=(), flown_caption=""):
    """Return the picture as SVG text. North is up.

    flown: the real path in metres, if the route has been flown.
    """
    points = [*plan.area, *plan.route, *flown, (0, 0)]
    border = max(plan.strip_width_m, plan.view_along_m) / 2
    left = min(x for x, _ in points) - border
    right = max(x for x, _ in points) + border
    bottom = min(y for _, y in points) - border
    top = max(y for _, y in points) + border
    scale = (WIDTH - 2 * MARGIN) / max(right - left, top - bottom)
    width = (right - left) * scale + 2 * MARGIN
    map_height = (top - bottom) * scale + 2 * MARGIN
    height = map_height + (73 if flown else 50)

    def place(point):
        x = MARGIN + (point[0] - left) * scale
        y = MARGIN + (top - point[1]) * scale
        return f"{x:.1f},{y:.1f}"

    def path(corners):
        return " ".join(map(place, corners))

    def text(x, y, words, extra=""):
        return f'<text x="{x:.1f}" y="{y:.1f}" {extra}>{words}</text>'

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0f} {height:.0f}" '
        'font-family="Helvetica, Arial, sans-serif" font-size="15" fill="#1f2937">',
        '<defs><marker id="arrow" viewBox="0 0 10 10" refX="5" refY="5" '
        'markerWidth="5" markerHeight="5" orient="auto">'
        '<path d="M0,0 L10,5 L0,10 z" fill="#1d4ed8"/></marker></defs>',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
    ]
    # What the camera sees along each line. Overlaps look darker.
    for a, b in zip(plan.route[::2], plan.route[1::2]):
        extra = plan.view_along_m / 2 / math.dist(a, b)
        ahead = ((b[0] - a[0]) * extra, (b[1] - a[1]) * extra)
        ends = [(a[0] - ahead[0], a[1] - ahead[1]), (b[0] + ahead[0], b[1] + ahead[1])]
        parts.append(
            f'<polyline points="{path(ends)}" stroke="#60a5fa" stroke-opacity="0.25" '
            f'stroke-width="{plan.strip_width_m * scale:.1f}" fill="none"/>'
        )
    side = plan.unseen_square_m
    for x, y in plan.unseen:
        px, py = place((x - side / 2, y + side / 2)).split(",")
        parts.append(
            f'<rect class="unseen" x="{px}" y="{py}" width="{side * scale:.1f}" '
            f'height="{side * scale:.1f}" fill="#dc2626"/>'
        )
    parts.append(
        f'<polygon points="{path(plan.area)}" fill="none" stroke="#b45309" '
        'stroke-width="3"/>'
    )
    # The way there and back is dashed.
    for a, b in [((0, 0), plan.route[0]), (plan.route[-1], (0, 0))]:
        parts.append(
            f'<polyline points="{path([a, b])}" stroke="#6b7280" stroke-width="2" '
            'stroke-dasharray="7 6" fill="none"/>'
        )
    parts.append(
        f'<polyline points="{path(plan.route)}" stroke="#1d4ed8" stroke-width="2.5" '
        'fill="none"/>'
    )
    if flown:
        parts.append(
            f'<polyline class="flown" points="{path(flown)}" stroke="#db2777" '
            'stroke-width="2.5" stroke-linejoin="round" fill="none"/>'
        )
    # An arrow in the middle of each line shows the direction.
    for a, b in zip(plan.route[::2], plan.route[1::2]):
        middle = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        parts.append(
            f'<polyline points="{path([a, middle, b])}" stroke="none" fill="none" '
            'stroke-width="2.5" marker-mid="url(#arrow)"/>'
        )
    for point, name, colour in [
        (plan.route[0], "Start", "#1d4ed8"),
        (plan.route[-1], "End", "#1d4ed8"),
        ((0, 0), "Takeoff and landing", "#15803d"),
    ]:
        x, y = map(float, place(point).split(","))
        parts.append(f'<circle cx="{x}" cy="{y}" r="7" fill="{colour}"/>')
        parts.append(text(
            x + 11, y + 20, name,
            'font-weight="bold" stroke="#ffffff" stroke-width="4" paint-order="stroke"',
        ))
    # Scale bar: the biggest round number that fits in a quarter of the picture.
    longest = width / 4 / scale
    step = 10 ** math.floor(math.log10(longest))
    bar = next(n * step for n in (5, 2, 1) if n * step <= longest)
    y = map_height - 22
    parts.append(
        f'<path d="M20,{y - 5:.1f} v10 M20,{y:.1f} h{bar * scale:.1f} m0,-5 v10" '
        'stroke="#1f2937" stroke-width="2" fill="none"/>'
    )
    parts.append(text(28 + bar * scale, y + 5, f"{bar:g} m"))
    parts.append(text(width - 40, 32, "N", 'text-anchor="middle" font-weight="bold"'))
    parts.append(
        f'<path d="M{width - 40:.1f},38 l7,20 l-7,-5 l-7,5 z" fill="#1f2937"/>'
    )
    caption = (
        f"{plan.height_m:g} m high · {plan.line_count} lines · "
        f"{plan.distance_m:.0f} m · about {plan.flight_time_s / 60:.1f} min"
    )
    if flown:
        caption = f"Planned (blue): {caption}"
        parts.append(text(
            20, map_height + 28, f"Real (pink): {flown_caption}", 'fill="#be185d"'
        ))
    parts.append(text(20, map_height + 5, caption))
    parts.append(text(
        20, height - 22,
        "Orange: area to search. Light blue: ground the camera sees. Red: not seen.",
        'fill="#6b7280"',
    ))
    parts.append("</svg>\n")
    return "\n".join(parts)
