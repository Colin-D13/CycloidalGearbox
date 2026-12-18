# Multi-disc fork
Fork of woodenCaliper/CycloidalDrive (MIT). Run **CycloidalGearbox** from Scripts and Add-Ins.
* 1 to 8 discs, spaced 360/n degrees around the eccentric; each disc's profile is turned by -phase/ratio so all discs mesh and share the output pins
* Sliders with live 3D (or 2D outline) preview; OK keeps the previewed result
* Rerun the tool to edit a gearbox it made: pick it under "Gearbox" (defaults to the selected/latest one); it is rebuilt in place (one timeline group per gearbox, inputs stored in the design)
* Clearance slider: gap between teeth and ring pins, and between output pins and holes
* 3D bodies: discs, ring pins, output pins, one eccentric cam per disc
* Disc profile is a closed cubic B-spline through equal-arc-length points (within 0.001 mm of the exact curve at 20 pts/tooth); builds in about 1-3 s
* Errors go to `error.log` next to the script

---

# Fusion 360 script for creating a cycloidal drive sketch
This script can create the parts of a cycloidal drive:
* Cycloidal gear (gray)
    * Trochoidal parallel curve
    * Centre hole
    * Surrounding holes
* Ring pins (yellow)
* Output disk pins (green)

<img src="./image/cyclo_description_image_opt.png" width="300">

# How to use
Clone this into:

Windows – `%appdata%\Autodesk\Autodesk Fusion 360\API\Scripts\`  
Mac – `$HOME/Library/Application Support/Autodesk/Autodesk Fusion 360/API/Scripts/`

## Required parameters
You need at least 5 parameters.

<img src="./image/necessary param image.png" width="300">

#### Reduction ratio
Reduction ratio = 1 - (number of ring pins / number of cycloidal gear teeth)  
This script only supports the maximum reduction ratio,  
so the number of ring pins = the number of cycloidal gear teeth + 1.

#### Eccentric amount
The distance between the centre of the ring pin pitch circle and the centre of the cycloidal gear.

#### Ring pin diameter
The diameter of each ring pin.

#### Ring pin pitch diameter
The diameter of the circle that passes through the centres of all ring pins.

#### Cycloidal curve points per tooth
This script draws the curve with the spline command,  
so you need to choose the number of points.  
With too few points, the cycloidal curve is inaccurate.  
With too many points, the script runs slowly.

## Optional parameters
If you want to draw more, you can draw a centre hole, surrounding holes and output disk pins.

<img src="./image/optional param image.png" width="300">

#### Draw centre hole (cycloidal gear centre hole)
If checked, a centre hole is drawn and you can set its diameter.

#### Diameter (cycloidal gear centre hole)
The centre hole diameter.

#### Draw surrounding holes (cycloidal gear to output disk)
If checked, the surrounding holes are drawn and you can set their parameters.

#### Draw output disk pins (cycloidal gear to output disk)
If checked, the output disk pins are drawn and you can set their parameters.

#### Set by (cycloidal gear to output disk)
The surrounding hole parameters are linked to the output disk pin parameters.  
You can choose whether to set the surrounding hole parameters or the output disk pin parameters.

#### Hole (pin) count
The number of surrounding holes or output disk pins.

#### Hole (pin) diameter
The diameter of the surrounding holes or output disk pins.  
Surrounding hole diameter - output disk pin diameter = 2 × eccentric amount

#### Centre to hole (pin) distance
The distance from the centre of the cycloidal gear to the surrounding holes,  
or from the centre of the output disk to the output disk pins.

## Detail settings
You can set parameters unrelated to the cycloidal drive itself.

<img src="./image/detail setting image.png" width="300">

#### Sketch (separate)
If checked, 3 sketches are created (cycloidal gear, ring pins, output disk).  
Otherwise, 1 sketch is created.

#### Component (separate)
If checked, 3 components are created, each with its own sketch.  
Otherwise, the sketch is created in the active component.
