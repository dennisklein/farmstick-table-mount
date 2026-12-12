"""Mass and centre of gravity of the unit that moves about the pivot P, from the CAD.
Printed parts: mesh volume with the same shell + 40 % infill estimate as print_plates.py.
Hardware: a short list below. Writes mass_props.json (read by loads.py)."""
import sys, os, json, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
RHO, RHO_TPU = 1.24, 1.21             # g/cm3
MOVING = ['side_plate_L', 'side_plate_R', 'xbrace', 'platform', 'hinge_tube', 'cap_leg_L', 'cap_leg_R', 'cap_bridge', 'tpu_pad']
CAP = ['cap_leg_L', 'cap_leg_R', 'cap_bridge', 'tpu_pad']


def hardware(fm):
    """(name, grams, (x, z)) of the steel that moves with the frame."""
    H, P = fm.H, fm.P
    xb = [sum(c[i] for c in fm.XB_HOLES)/len(fm.XB_HOLES) for i in (0, 1)]
    pl = [sum(c[i] for c in fm.PL_HOLES)/len(fm.PL_HOLES) for i in (0, 1)]
    w6 = 1.0                                                # DIN 125 M6 washer under every M6 head
    return [('608ZZ at the pivot, 2', 24, P), ('608ZZ at the hinge, 2', 24, H),
            ('hinge axle M8x160, 2 nuts, 2 washers, 2 shims', 66, H),
            ('x-brace: %d M6x12, washers, inserts' % (2*len(fm.XB_HOLES)), len(fm.XB_HOLES)*2*(5.5 + w6 + 1.5), xb),
            ('platform: %d M6x20, washers, inserts' % (2*len(fm.PL_HOLES)), len(fm.PL_HOLES)*2*(7.5 + w6 + 1.5), pl),
            ('cap: 4 M3x12, 4 inserts, spools, springs', 20, (fm.BR_X[0]/2 + fm.BR_X[1]/2, -40.0))]


def compute():
    import trimesh, cadquery as cq, foldmount as fm
    parts = fm.build_all(); parts['tpu_pad'] = fm.tpu_pad(True)
    out = {'parts': {}, 'hardware': []}
    tmp = tempfile.mkdtemp()
    for k in MOVING:
        fn = os.path.join(tmp, k + '.stl'); cq.exporters.export(parts[k], fn, tolerance=0.05, angularTolerance=0.1)
        m = trimesh.load(fn)
        shell = min(m.volume, m.area*1.7)                    # as in print_plates.py
        infill = fm.PLAT_INFILL if k == 'platform' else 0.40
        g = (RHO_TPU*m.volume if k == 'tpu_pad' else RHO*(shell + infill*(m.volume - shell)))/1000
        out['parts'][k] = dict(mass_g=round(float(g), 1), cg=[round(float(m.center_mass[0]), 1), round(float(m.center_mass[2]), 1)])
    for n, g, c in hardware(fm):
        out['hardware'].append(dict(name=n, mass_g=round(g, 1), cg=[round(c[0], 1), round(c[1], 1)]))

    def total(items):
        m = sum(i['mass_g'] for i in items)
        return dict(mass_kg=round(m/1000, 3), cg=[round(sum(i['mass_g']*i['cg'][j] for i in items)/m, 1) for j in (0, 1)])
    out['moving'] = total(list(out['parts'].values()) + out['hardware'])
    out['cap'] = total([out['parts'][k] for k in CAP] + out['hardware'][-1:])
    return out


def write():
    out = compute()
    json.dump(out, open(os.path.join(HERE, 'mass_props.json'), 'w'), indent=1)
    return out


if __name__ == '__main__':
    o = write()
    for k, v in o['parts'].items():
        print('  %-14s %6.1f g  at x %7.1f  z %7.1f' % (k, v['mass_g'], *v['cg']))
    for v in o['hardware']:
        print('  %-44s %6.1f g' % (v['name'], v['mass_g']))
    print('moving unit %.3f kg, centre of gravity x %.1f  z %.1f' % (o['moving']['mass_kg'], *o['moving']['cg']))
    print('of that the cap %.3f kg' % o['cap']['mass_kg'])
