"""Side-plate check on the final geometry: mass of the moving unit from the CAD, then the 2D FE
of the v2 and the optimised plate for both load paths (-> mass_props.json, verify.json, vm_*.png).
Run hand_calcs.py after it; budget.py (3D, slow) gives the deflection budget."""
import sys
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import mass_props
mass_props.write()            # loads.py reads the mass and the centre of gravity from this file
import verify
verify.main()
