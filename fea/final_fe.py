import numpy as np, sys, json
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm
import verify as V
R=[V.analyse('v2',fm.side_plate(+1,optimised=False)),V.analyse('opt',fm.side_plate(+1,optimised=True))]
json.dump(R,open('verify.json','w'),indent=1)
for r in R:
    print(r['label'],'volume %.1f cm3'%r['vol_cm3'])
    for o in r['res']: print('   %-32s grip %.2f mm  vm %.1f MPa  plunger %.0f N  pivot %.0f N'%(o['case'],o['grip_mm'],o['vm_max'],o['plunger_N'],o['pivot_N']))
# hanger stress with its loads

