"""Simple closed solids with flat faces for 3 mm round parts, and their STEP text."""
import math, os

N = 16


def led_solids(profile=((1.9, 0.0), (1.9, 1.0), (1.5, 1.0), (1.5, 3.8), (1.3, 4.55), (0.75, 5.1)), tip=5.3):
    """Closed solids as lists of flat faces (corner lists, counter-clockwise from outside)."""
    ring = lambda r, z: [(1.27 + r * math.cos(2 * math.pi * k / N), r * math.sin(2 * math.pi * k / N), z) for k in range(N)]
    rings = [ring(r, z) for r, z in profile]
    faces = [rings[0][::-1]]
    for a, b in zip(rings, rings[1:]):
        for k in range(N):
            j = (k + 1) % N
            faces.append([a[k], a[j], b[j], b[k]])
    top = (1.27, 0.0, tip)
    faces += [[rings[-1][k], rings[-1][(k + 1) % N], top] for k in range(N)]
    solids = [faces]
    for x in (0.0, 2.54):
        h = 0.25
        lo = [(x - h, -h, -3.5), (x + h, -h, -3.5), (x + h, h, -3.5), (x - h, h, -3.5)]
        hi = [(p[0], p[1], profile[0][1]) for p in lo]
        solids.append([lo[::-1], hi] + [[lo[k], lo[(k + 1) % 4], hi[(k + 1) % 4], hi[k]] for k in range(4)])
    return solids


def sensor_solids(base=7.0):
    """PDIC144-6C/L378: flange 3.8 x 1, body 3.0, flat lens, 3.2 mm high, standing on legs `base` mm long."""
    return led_solids(((1.9, base), (1.9, base + 1.0), (1.5, base + 1.0), (1.5, base + 3.2)), base + 3.2)


def step_text(solids, name='LED'):
    lines = []

    def add(s):
        lines.append(s)
        return len(lines)

    def direction(v):
        n = math.sqrt(sum(c * c for c in v))
        return add("DIRECTION('',(%.9f,%.9f,%.9f))" % tuple(c / n for c in v))

    sub = lambda a, b: [a[k] - b[k] for k in range(3)]
    cross = lambda a, b: [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    point = lambda p: add("CARTESIAN_POINT('',(%.6f,%.6f,%.6f))" % tuple(p))
    breps = []
    for faces in solids:
        vertex, edge, made = {}, {}, []
        for f in faces:
            for p in f:
                if p not in vertex:
                    vertex[p] = add("VERTEX_POINT('',#%d)" % point(p))
            loop = []
            for a, b in zip(f, f[1:] + f[:1]):
                if (b, a) in edge:
                    loop.append(add("ORIENTED_EDGE('',*,*,#%d,.F.)" % edge[(b, a)]))
                    continue
                vector = add("VECTOR('',#%d,1.)" % direction(sub(b, a)))
                line = add("LINE('',#%d,#%d)" % (point(a), vector))
                edge[(a, b)] = add("EDGE_CURVE('',#%d,#%d,#%d,.T.)" % (vertex[a], vertex[b], line))
                loop.append(add("ORIENTED_EDGE('',*,*,#%d,.T.)" % edge[(a, b)]))
            normal = direction(cross(sub(f[1], f[0]), sub(f[2], f[1])))
            place = add("AXIS2_PLACEMENT_3D('',#%d,#%d,#%d)" % (point(f[0]), normal, direction(sub(f[1], f[0]))))
            plane = add("PLANE('',#%d)" % place)
            bound = add("FACE_OUTER_BOUND('',#%d,.T.)" % add("EDGE_LOOP('',(%s))" % ",".join("#%d" % n for n in loop)))
            made.append(add("ADVANCED_FACE('',(#%d),#%d,.T.)" % (bound, plane)))
        breps.append(add("MANIFOLD_SOLID_BREP('',#%d)" % add("CLOSED_SHELL('',(%s))" % ",".join("#%d" % n for n in made))))
    context = add("APPLICATION_CONTEXT('automotive design')")
    add("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#%d)" % context)
    product = add("PRODUCT('%s','%s','',(#%d))" % (name, name, add("PRODUCT_CONTEXT('',#%d,'mechanical')" % context)))
    formation = add("PRODUCT_DEFINITION_FORMATION('','',#%d)" % product)
    definition = add("PRODUCT_DEFINITION('design','',#%d,#%d)"
                     % (formation, add("PRODUCT_DEFINITION_CONTEXT('part definition',#%d,'design')" % context)))
    shape = add("PRODUCT_DEFINITION_SHAPE('','',#%d)" % definition)
    mm_ = add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")
    rad = add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))")
    ster = add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())")
    fuzz = add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05),#%d,'distance_accuracy_value','')" % mm_)
    space = add("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#%d)) "
                "GLOBAL_UNIT_ASSIGNED_CONTEXT((#%d,#%d,#%d)) REPRESENTATION_CONTEXT('',''))" % (fuzz, mm_, rad, ster))
    origin = add("AXIS2_PLACEMENT_3D('',#%d,#%d,#%d)" % (point((0, 0, 0)), direction((0, 0, 1)), direction((1, 0, 0))))
    rep = add("ADVANCED_BREP_SHAPE_REPRESENTATION('',(#%d,%s),#%d)" % (origin, ",".join("#%d" % b for b in breps), space))
    add("SHAPE_DEFINITION_REPRESENTATION(#%d,#%d)" % (shape, rep))
    body = "\n".join("#%d = %s;" % (k, s) for k, s in enumerate(lines, 1))
    return ("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('LED'),'2;1');\nFILE_NAME('LED','',(''),(''),'','','');\n"
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n%s\nENDSEC;\nEND-ISO-10303-21;\n" % body)


def write_sensor(root):
    folder = os.path.join(root, "3d")
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, "PDIC144-6C-L378.step")
    with open(path, "w", encoding="ascii") as h:
        h.write(step_text(sensor_solids(), "PDIC144-6C-L378"))
    return path
