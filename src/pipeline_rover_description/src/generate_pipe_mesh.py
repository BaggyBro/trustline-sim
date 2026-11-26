import math
import os

INNER_RADIUS = 0.15
OUTER_RADIUS = 0.16
LENGTH = 5.0
SEGMENTS = 64

PACKAGE_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUTPUT = os.path.join(PACKAGE_ROOT, "meshes", "pipeline_pipe.stl")


def vertex(x, radius, angle):
    y = radius * math.cos(angle)
    z = radius * math.sin(angle)
    return (x, y, z)


def normal(a, b, c):
    ux = b[0] - a[0]
    uy = b[1] - a[1]
    uz = b[2] - a[2]

    vx = c[0] - a[0]
    vy = c[1] - a[1]
    vz = c[2] - a[2]

    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx

    length = math.sqrt(nx * nx + ny * ny + nz * nz)

    if length == 0:
        return (0.0, 0.0, 0.0)

    return (
        nx / length,
        ny / length,
        nz / length,
    )


def write_triangle(file, a, b, c):
    nx, ny, nz = normal(a, b, c)

    file.write(f"  facet normal {nx:.6e} {ny:.6e} {nz:.6e}\n")
    file.write("    outer loop\n")
    file.write(f"      vertex {a[0]:.6f} {a[1]:.6f} {a[2]:.6f}\n")
    file.write(f"      vertex {b[0]:.6f} {b[1]:.6f} {b[2]:.6f}\n")
    file.write(f"      vertex {c[0]:.6f} {c[1]:.6f} {c[2]:.6f}\n")
    file.write("    endloop\n")
    file.write("  endfacet\n")


def generate():
    os.makedirs(os.path.dirname(OUTPUT), exist_ok=True)

    with open(OUTPUT, "w") as f:
        f.write("solid pipeline_pipe\n")

        for i in range(SEGMENTS):
            a0 = 2.0 * math.pi * i / SEGMENTS
            a1 = 2.0 * math.pi * (i + 1) / SEGMENTS

            outer_front_0 = vertex(0.0, OUTER_RADIUS, a0)
            outer_front_1 = vertex(0.0, OUTER_RADIUS, a1)
            outer_back_0 = vertex(LENGTH, OUTER_RADIUS, a0)
            outer_back_1 = vertex(LENGTH, OUTER_RADIUS, a1)

            inner_front_0 = vertex(0.0, INNER_RADIUS, a0)
            inner_front_1 = vertex(0.0, INNER_RADIUS, a1)
            inner_back_0 = vertex(LENGTH, INNER_RADIUS, a0)
            inner_back_1 = vertex(LENGTH, INNER_RADIUS, a1)

            # Outer cylindrical surface (outward facing normal: +r)
            write_triangle(f, outer_front_0, outer_back_1, outer_back_0)
            write_triangle(f, outer_front_0, outer_front_1, outer_back_1)

            # Inner cylindrical surface (inward facing normal: -r)
            write_triangle(f, inner_front_0, inner_back_0, inner_back_1)
            write_triangle(f, inner_front_0, inner_back_1, inner_front_1)

            # Front annular cap at x = 0 (normal: -X)
            write_triangle(f, outer_front_0, inner_front_0, inner_front_1)
            write_triangle(f, outer_front_0, inner_front_1, outer_front_1)

            # Back annular cap at x = LENGTH (normal: +X)
            write_triangle(f, outer_back_0, outer_back_1, inner_back_1)
            write_triangle(f, outer_back_0, inner_back_1, inner_back_0)

        f.write("endsolid pipeline_pipe\n")


if __name__ == "__main__":
    generate()
    print(f"Created: {OUTPUT}")
