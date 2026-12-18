# Cycloidal gearbox generator for Fusion 360 (multi-disc fork).
# Based on woodenCaliper/CycloidalDrive (MIT). The cycloid math below is the original's;
# this fork adds 1 to N phase-shifted discs, 3D bodies (discs, ring pins, output pins, eccentric cams),
# clearance, slider inputs with live preview, and re-editing a gearbox it made earlier.
import adsk.core, adsk.fusion, traceback
import math, json, os

HERE = os.path.dirname(os.path.abspath(__file__))
ERROR_LOG = os.path.join(HERE, "error.log")

COMMAND_ID = "cycloidal_gearbox_multi_disc"
COMMAND_NAME = "Cycloidal gearbox"
COMMAND_DESCRIPTION = "Create or edit a cycloidal gearbox with one or more phase-shifted discs"
ATTR_GROUP = "CycloidalGearboxLastInputs2"      # last-used inputs (v2: slider values in cm)
INST_GROUP = "CycloidalGearboxInstances"         # design attributes: instance name -> its inputs (JSON)
INST_PREFIX = "Cycloidal gearbox"

# ---- command input ids ----
ID_EDIT     = "edit_target"
ID_PREVIEW  = "preview_mode"
ID_TAB_MAIN = "tab_main"
ID_TAB_DISC = "tab_disc"
ID_TAB_3D   = "tab_3d"
ID_IMG_MAIN = "img_main"
ID_IMG_DISC = "img_disc"
ID_RATIO    = "ratio"
ID_ECC      = "eccentric"
ID_PIN_D    = "ring_pin_dia"
ID_PIN_PD   = "ring_pin_pitch_dia"
ID_PLOT     = "plot_num"
ID_DISC_N   = "disc_num"
ID_CLEAR    = "clearance"
ID_STATUS   = "status"
ID_CH_DRAW  = "center_hole_draw"
ID_CH_D     = "center_hole_dia"
ID_OUT_DRAW = "output_draw"
ID_OUT_N    = "output_pin_num"
ID_OUT_D    = "output_pin_dia"
ID_OUT_PD   = "output_pin_pitch_dia"
ID_BODIES   = "create_bodies"
ID_DISC_T   = "disc_thickness"
ID_DISC_GAP = "disc_gap"
ID_OVERHANG = "pin_overhang"
ID_CAMS     = "create_cams"
ID_CAM_D    = "cam_dia"

SAVED_IDS = [ID_RATIO, ID_DISC_N, ID_ECC, ID_PIN_D, ID_PIN_PD, ID_PLOT, ID_CLEAR,
             ID_CH_DRAW, ID_CH_D, ID_OUT_DRAW, ID_OUT_N, ID_OUT_D, ID_OUT_PD,
             ID_BODIES, ID_DISC_T, ID_DISC_GAP, ID_OVERHANG, ID_CAMS, ID_CAM_D]

PREVIEW_MODES = ["Live 3D", "Live 2D outline (faster)", "Off"]
NEW_ITEM = "New gearbox"

_app = None
_ui = None
handlers = []

##
# @brief 合成シンプソン法による近似積分
# @param func f(x)の関数、例)lambda x:x**3
# @param upper 積分範囲の上限
# @param lower 積分範囲の下限
# @param splitNum 何分割するか、偶数のみ
def compositeSimpson(func,upper,lower, splitNum):
    splitNum=int(splitNum)
    if splitNum&0b1:    #奇数
        splitNum += 1
    h = (upper-lower)/splitNum
    ysum = func(lower) + 4*func(lower+h) + func(upper)
    for i in range(2,splitNum)[::2]:
        ysum += 2*func(lower+i*h) + 4*func(lower+(i+1)*h)
    return h/3*(ysum)

##
# @brief 二分法
def bisectionMethod(func, upper, lower, maxError, maxCalcTimes=100):
    maxError=abs(maxError)
    calcTimes=0
    while True:
        calcTimes+=1
        x = (upper+lower)/2.0
        if (0.0 < func(x)*func(upper)):#符号判定
            upper=x
        else:
            lower=x
        if (upper-lower<=maxError):
            return x
        elif (calcTimes==maxCalcTimes):
            # _ui.messageBox("error")
            return x

##
# @brief func(x)=0のxを数値解法によって求める
# @detail ニュートン法と中心差分近似微分を使用
# @param func =0の関数
# @param initialValue ニュートン法の初期値
# @param maxError 解xの許容誤差
# @param maxCalcTimes 最大試行回数
# @return x
def numericalAnalysis(func, initialValue, maxError, maxCalcTimes=100):
    maxError = abs(maxError)
    calcTimes=0
    x = initialValue
    dfx = lambda x: (func(x*1.000001)-func(x*0.999999)) / (x*0.000002)
    while True:
        calcTimes+=1
        xn = x-func(x)/dfx(x)
        if abs(xn-x)<=maxError:
            return xn
        elif calcTimes==maxCalcTimes:
            # _ui.messageBox("error")
            return xn
        x = xn

##
# @brief サイクロ減速機の部品の値を取得するクラス
class CycloidalReducer():
    ##
    # @brief パラメータの設定
    # @param ringPinNum 外ピンの数
    # @param ringPinRadius 外ピン半径
    # @param ringPinPitchRadius 外ピンの配置半径
    # @param eccentricAmount 偏心量
    def __init__(self, ringPinNum, ringPinRadius, ringPinPitchRadius, eccentricAmount):
        if(ringPinNum<2) or (ringPinRadius<=0) \
            or (ringPinPitchRadius<=0) or (eccentricAmount<=0):
            raise ValueError("invalid argument (pin count must be at least 2, sizes greater than 0)")

        self.ringPinNum              = ringPinNum           #外ピン数
        self.ringPinRadius           = ringPinRadius        #外歯半径
        self.ringPinPitchRadius      = ringPinPitchRadius   #外ピン配置半径

        self.trochoidalGearToothNum  = ringPinNum-1         #内歯数
        self.eccentricAmount         = eccentricAmount      #偏心量
        self.reductionRatio = self.trochoidalGearToothNum / (self.ringPinNum - self.trochoidalGearToothNum)#減速比

        self.rm = self.ringPinPitchRadius/(self.reductionRatio+1)  #定円半径
        self.rc = self.rm*self.reductionRatio                      #動円半径
        self.rd = self.eccentricAmount                              #動円の描画半径
        self.d  = self.ringPinRadius                                #オフセット量

    #曲線が特異点を有しているかチェック
    def hasSingularPoint(self):
        #エピトロコイド曲線の特異点チェック
        if(self.eccentricAmount*self.ringPinNum >= self.ringPinPitchRadius):
            return True
        #エピトロコイド平行曲線の特異点チェック
        if self.getMaxOffset() < self.ringPinRadius:
            return True
        return False

    ## x of trochoid curve
    # \f$f_{x_a}(p)\f$
    # @param p parameter [rad]
    def fxa(self, p):
        return (self.rc+self.rm)*math.cos(p) - self.rd*math.cos((self.rc+self.rm)/self.rm*p)
    ## y of trochoid curve
    # @brief \f$f_{y_a}(p)\f$
    # @param p parameter [rad]
    def fya(self, p):
        return (self.rc+self.rm)*math.sin(p) - self.rd*math.sin((self.rc+self.rm)/self.rm*p)
    ## x of differential trochoid curve
    # @brief \f$ \frac{dfx_a}{dp} \f$
    # @param p parameter [rad]
    def dfxa(self, p):
        return -(self.rc+self.rm)*math.sin(p) + ((self.rc+self.rm)/self.rm)*self.rd*math.sin((self.rc+self.rm)/self.rm*p)
    ## y of differential trochoid curve
    # @brief \f$ \frac{dfy_a}{dp} \f$
    # @param p parameter [rad]
    def dfya(self, p):
        return (self.rc+self.rm)*math.cos(p) - ((self.rc+self.rm)/self.rm)*self.rd*math.cos((self.rc+self.rm)/self.rm*p)
    ## x of 2nd order differential trochoid curve
    # @brief \f$ \frac{d^2fx_a}{dp^2} \f$
    # @param p parameter [rad]
    def ddfxa(self, p):
        return -(self.rc+self.rm)*math.cos(p) + ((self.rc+self.rm)/self.rm)**2 * self.rd*math.cos((self.rc+self.rm)/self.rm*p)
    ## y of 2nd order differential trochoid curve
    # @brief \f$ \frac{d^2fy_a}{dp^2} \f$
    # @param p parameter [rad]
    def ddfya(self, p):
        return -(self.rc+self.rm)*math.sin(p) + ((self.rc+self.rm)/self.rm)**2 * self.rd*math.sin((self.rc+self.rm)/self.rm*p)
    ## x of 3rd order differential trochoid curve
    # @brief \f$ \frac{d^3fx_a}{dp^3} \f$
    # @param p parameter [rad]
    def dddfxa(self, p):
        return +(self.rc+self.rm)*math.sin(p) - ((self.rc+self.rm)/self.rm)**3 * self.rd*math.sin((self.rc+self.rm)/self.rm*p)
    ## y of 3rd order differential trochoid curve
    # @brief \f$ \frac{d^3fy_a}{dp^3} \f$
    # @param p parameter [rad]
    def dddfya(self, p):
        return -(self.rc+self.rm)*math.cos(p) + ((self.rc+self.rm)/self.rm)**3 * self.rd*math.cos((self.rc+self.rm)/self.rm*p)

    ## x of trochoidal parallel curve
    # @brief \f$f_{x_p}(p)\f$
    # @param p parameter [rad]
    def fxp(self, p):
        dxa, dya = self.dfxa(p), self.dfya(p)
        return self.fxa(p) - self.d*dya / math.sqrt(dxa**2+dya**2)
    ## y of trochoidal parallel curve
    # @brief \f$f_{y_p}(p)\f$
    # @param p parameter [rad]
    def fyp(self, p):
        dxa, dya = self.dfxa(p), self.dfya(p)
        return self.fya(p) + self.d*dxa / math.sqrt(dxa**2+dya**2)
    ## x of differential trochoidal parallel curve
    # @brief \f$ \frac{dfx_a}{dp} \f$
    # @param p parameter [rad]
    def dfxp(self, p):
        dxa,  dya  = self.dfxa(p),  self.dfya(p)
        ddxa, ddya = self.ddfxa(p), self.ddfya(p)
        D = self.d
        return dxa * (1 + D*(-dxa*ddya + dya*ddxa)/(dxa**2+dya**2)**(3/2) )
    ## y of differential trochoidal parallel curve
    # @brief \f$ \frac{dfy_a}{dp} \f$
    # @param p parameter [rad]
    def dfyp(self, p):
        dxa,  dya  = self.dfxa(p),  self.dfya(p)
        ddxa, ddya = self.ddfxa(p), self.ddfya(p)
        D    = self.d
        return dya * (1 + D*(dya*ddxa - dxa*ddya)/(dxa**2+dya**2)**(3/2) )
    ## x of 2nd order differential trochoidal parallel curve
    # @brief \f$ \frac{d^2fx_a}{dp^2} \f$
    # @param p parameter [rad]
    def ddfxp(self, p):
        dxa,   dya   = self.dfxa(p),   self.dfya(p)
        ddxa,  ddya  = self.ddfxa(p),  self.ddfya(p)
        dddxa, dddya = self.dddfxa(p), self.dddfya(p)
        D = self.d
        w = dxa**2+dya**2
        return ddxa   * 1 \
               -dddya * D*w**-0.5 \
               -ddya  * -2*D*(dxa*ddxa+dya*ddya)*w**-1.5 \
               -dya   * -D*((ddxa**2 + dxa*dddxa + ddya**2 + dya*dddya)*w**-1.5 -3*(dxa*ddxa+dya*ddya)**2*w**-2.5)
    ## y of 2nd order differential trochoidal parallel curve
    # @brief \f$ \frac{d^2fy_a}{dp^2} \f$
    # @param p parameter [rad]
    def ddfyp(self, p):
        dxa,   dya   = self.dfxa(p),   self.dfya(p)
        ddxa,  ddya  = self.ddfxa(p),  self.ddfya(p)
        dddxa, dddya = self.dddfxa(p), self.dddfya(p)
        D = self.d
        w = dxa**2+dya**2
        return +ddya  * 1 \
               +dddxa * D*w**-0.5 \
               +ddxa  * -2*D*(dxa*ddxa+dya*ddya)*w**-1.5 \
               +dxa   * -D*((ddxa**2 + dxa*dddxa + ddya**2 + dya*dddya)*w**-1.5 -3*(dxa*ddxa+dya*ddya)**2*w**-2.5)

    ## Pressure angle of trochoidal parallel curve
    # @param p parameter [rad]
    def fa(self, p):
        a = math.atan2(self.dfyp(p),self.dfxp(p)) - math.atan2(self.fyp(p),self.fxp(p))
        return a #if a>=0 else a+2*math.pi
    ## Pressure angle of differential trochoidal parallel curve
    # @param p parameter [rad]
    def dfa(self, p):
        xp, yp  = self.fxp(p), self.fyp(p)
        dxp, dyp  = self.dfxp(p), self.dfyp(p)
        ddxp, ddyp = self.ddfxp(p), self.ddfyp(p)
        return (dxp*ddyp - ddxp*dyp)/(dxp**2+dyp**2) - (xp*dyp - dxp*yp)/(xp**2+yp**2)
    ## Get minimum pressure angle
    def getMinimumPressureAngle(self):
        lastPOneTooth = 2*math.pi/self.trochoidalGearToothNum
        maxError=0.00001
        # minP = numericalAnalysis(self.dfa, lastPOneTooth/4.0, maxError)
        minP = bisectionMethod(self.dfa, lastPOneTooth/2, 0, maxError)
        minAngle = self.fa(minP)
        return minAngle if minAngle<=math.pi/2.0 else math.pi-minAngle

    #トロコイド曲線の曲率半径
    def fcr(self, p):
        dxa, dya  = self.dfxa(p), self.dfya(p)
        ddxa, ddya = self.ddfxa(p), self.ddfya(p)
        numerator = (dxa**2 + dya**2)**1.5
        denominator = dxa*ddya - dya*ddxa
        return numerator / denominator

    ## 最大のオフセット量を取得
    # 曲率半径の極値から計算
    def getMaxOffset(self):
        (rc, rm, rd) = (self.rc, self.rm, self.rd)
        inacos = (2*rc*rd**2 - rc*rm**2 + rd**2*rm + rm**3)/(rd*rm*(rc+2*rm))
        if abs(inacos) <= 1:
            s = [self.fcr(rm/rc*math.pi), self.fcr(rm/rc*math.acos(inacos))]
            return min(s)
        else:
            return self.fcr(rm/rc*math.pi)

    ## 一定の範囲の周長の取得
    # @param upper 範囲の上限[rad]
    # @param lower 範囲の下限[rad]
    # @param splitNum 合成シンプソン法による近似積分の分割数
    def getPerimeter(self, upper, lower, splitNum=1000):
        dfl = lambda p: math.sqrt(self.dfxp(p)**2 + self.dfyp(p)**2) #周長の微分
        return compositeSimpson(dfl, upper, lower, splitNum)
    ## とある点から周長を一定の距離分なぞった点を取得
    def getConstDistancePoint(self, currentP, distance, upperP):
        f = lambda p: self.getPerimeter(p, currentP, 100)-distance
        # return numericalAnalysis(f,currentP, self.pointError)
        return bisectionMethod(f, upperP, currentP, self.pointError)

    ## トロコイド曲線の点をプロット
    # @return (list of [x,y], centre)
    def getTrochoidPoints(self, pointNum, shift=False):
        centre = [self.eccentricAmount,0] if shift else [0,0]
        lastPOneTooth = 2*math.pi/self.trochoidalGearToothNum
        pOneTooth = [i*lastPOneTooth/pointNum for i in range(pointNum)]

        #残りの歯の点をコピー&回転で作る
        pAllTooth = []
        for i in range(self.trochoidalGearToothNum):
            pAllTooth += [i*lastPOneTooth+p for p in pOneTooth]

        points=[]
        for p in pAllTooth:
            points.append([self.fxa(p)+centre[0], self.fya(p)+centre[1]])
        return (points, centre)

    ## トロコイド並行曲線の点のプロット
    # @return (list of [x,y], centre)
    def getTrochoidParallelCurvePoints(self, pointNum, shift=True):
        centre = [self.eccentricAmount,0] if shift else [0,0]
        lastPOneTooth = 2*math.pi/self.trochoidalGearToothNum

        perimeterOneTooth = self.getPerimeter(lastPOneTooth, 0, 1000)/pointNum
        self.pointError = perimeterOneTooth/pointNum/1000000

        pOneTooth=[0]
        for i in range(pointNum)[1:]:
            px = pOneTooth[-1]
            pOneTooth.append( self.getConstDistancePoint(px, perimeterOneTooth, lastPOneTooth) )

        #残りの歯の点をコピー&回転で作る
        pAllTooth = []
        for i in range(self.trochoidalGearToothNum):
            pAllTooth += [i*lastPOneTooth+p for p in pOneTooth]

        points=[]
        for p in pAllTooth:
            points.append([self.fxp(p)+centre[0], self.fyp(p)+centre[1]])
        return (points, centre)

    # @return [list of ring pin centre XY, radius]
    def getRingPinPoints(self):
        points = []
        for i in range(self.ringPinNum):
            theta = 2*math.pi * (i/self.ringPinNum)
            x = self.ringPinPitchRadius*math.cos(theta)
            y = self.ringPinPitchRadius*math.sin(theta)
            points.append([x,y])
        return (points, self.ringPinRadius)


# =====================================================================
# Multi-disc geometry (pure math, no Fusion calls)
# =====================================================================
class Params:
    pass


def rotate(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return x*c - y*s, x*s + y*c


def circlePositions(n, radius, cx=0.0, cy=0.0, phase=0.0):
    return [(cx + radius*math.cos(phase + 2*math.pi*k/n),
             cy + radius*math.sin(phase + 2*math.pi*k/n)) for k in range(n)]


def discLayout(p, i):
    """Disc i: eccentric phase delta = 360*i/n, centre on the eccentric, and the extra
    profile rotation -delta/Z so the disc still meshes with the ring pins while sharing
    the same output-hole orientation as every other disc."""
    delta = 2*math.pi*i/p.discNum
    center = (p.ecc*math.cos(delta), p.ecc*math.sin(delta))
    profileRot = -delta/p.toothNum
    return delta, center, profileRot


def discProfilePoints(localPts, center, profileRot):
    pts = []
    for (x, y) in localPts:
        rx, ry = rotate(x, y, profileRot)
        pts.append((rx + center[0], ry + center[1]))
    return pts


def outputHoleDia(p):
    return p.outPinD + 2*p.ecc + 2*p.clear


def profileReducer(p):
    """Disc profile is offset by pin radius + clearance, so every tooth clears every pin by p.clear."""
    return CycloidalReducer(p.ringPinNum, p.pinD/2.0 + p.clear, p.pinPD/2.0, p.ecc)


def profilePoints(cr, pointsPerTooth, oversample=40):
    """Disc profile points (disc-centred), equally spaced along the curve. Same result as the
    original getTrochoidParallelCurvePoints but O(n) (dense sample + arc-length resample),
    fast enough to rerun on every slider move."""
    Z = cr.trochoidalGearToothNum
    last = 2*math.pi/Z
    m = pointsPerTooth*oversample
    ps = [last*k/m for k in range(m + 1)]
    xy = [(cr.fxp(t), cr.fyp(t)) for t in ps]
    cum = [0.0]
    for k in range(1, len(xy)):
        cum.append(cum[-1] + math.hypot(xy[k][0] - xy[k-1][0], xy[k][1] - xy[k-1][1]))
    total = cum[-1]
    tooth, j = [], 0
    for n in range(pointsPerTooth):
        target = total*n/pointsPerTooth
        while cum[j+1] < target:
            j += 1
        f = (target - cum[j])/(cum[j+1] - cum[j]) if cum[j+1] > cum[j] else 0.0
        t = ps[j] + f*(ps[j+1] - ps[j])
        tooth.append(t)
    pts = []
    for i in range(Z):
        for t in tooth:
            pts.append((cr.fxp(i*last + t), cr.fyp(i*last + t)))
    return pts


def periodicControlPoints(Q, iters=60):
    """Control points of the uniform periodic cubic B-spline that passes exactly through Q
    (solves P[i-1] + 4 P[i] + P[i+1] = 6 Q[i]; Jacobi converges by 2x per pass)."""
    n = len(Q)
    P = [list(q) for q in Q]
    for _ in range(iters):
        P = [[(6*Q[i][c] - P[i-1][c] - P[(i+1) % n][c])/4.0 for c in range(2)] for i in range(n)]
    return P


def stackHeight(p):
    return p.discNum*p.discT + (p.discNum - 1)*p.discGap


def discRootRadius(cr, samples=400):
    """Smallest distance from disc centre to its tooth profile (sampled)."""
    last = 2*math.pi/cr.trochoidalGearToothNum
    return min(math.hypot(cr.fxp(last*k/samples), cr.fyp(last*k/samples)) for k in range(samples + 1))


def checkParams(p):
    """Returns (errors, infoLines)."""
    errs, info = [], []
    if p.ecc <= 0 or p.pinD <= 0 or p.pinPD <= 0:
        errs.append("Eccentric amount and ring pin sizes must be greater than 0.")
        return errs, info
    if p.ecc*p.ringPinNum >= p.pinPD/2.0:
        errs.append("Eccentric amount is too large: it must be under {:.2f} mm for this pin count "
                    "and pitch diameter.".format(p.pinPD/2.0/p.ringPinNum*10))
        return errs, info
    try:
        if p.clear < 0:
            errs.append("Clearance can't be negative.")
            return errs, info
        cr = profileReducer(p)
        if cr.hasSingularPoint():
            errs.append("The disc profile would intersect itself: reduce the ring pin diameter, clearance or eccentric amount.")
            return errs, info
    except (ValueError, ZeroDivisionError) as e:
        errs.append("Invalid parameters: {}.".format(e))
        return errs, info

    if 2*(p.pinPD/2.0)*math.sin(math.pi/p.ringPinNum) <= p.pinD:
        errs.append("Ring pins overlap each other: use a smaller pin diameter or a bigger pitch diameter.")

    try:
        info.append("Minimum pressure angle: {:.1f}°".format(cr.getMinimumPressureAngle()*180/math.pi))
    except Exception:
        pass
    discs = "1 disc" if p.discNum == 1 else "{} discs, {:.0f}° apart".format(p.discNum, 360.0/p.discNum)
    info.append("Ratio {}:1, {} ring pins, {}".format(p.toothNum, p.ringPinNum, discs))
    info.append("Clearance: {:.2f} mm (teeth to ring pins, output pins to holes)".format(p.clear*10))

    rootR = discRootRadius(cr)
    if p.drawCenter:
        if p.centerD <= 0:
            errs.append("Centre hole diameter must be greater than 0.")
        elif p.centerD/2.0 >= rootR:
            errs.append("Centre hole is too big: it cuts into the disc teeth.")
    if p.drawOutput:
        holeD = outputHoleDia(p)
        holeR, posR = holeD/2.0, p.outPD/2.0
        info.append("Output hole diameter: {:.2f} mm (pin + 2 × (eccentric + clearance))".format(holeD*10))
        if p.outPinD <= 0 or p.outPD <= 0:
            errs.append("Output pin sizes must be greater than 0.")
        else:
            if posR + holeR >= rootR:
                errs.append("Output holes break through the disc edge: shrink the pin circle or pin diameter.")
            if p.drawCenter and posR - holeR <= p.centerD/2.0:
                errs.append("Output holes overlap the centre hole: use a bigger pin circle or a smaller centre hole.")
            if p.outN > 1 and 2*posR*math.sin(math.pi/p.outN) <= holeD:
                errs.append("Output holes overlap each other: use fewer or smaller pins, or a bigger pin circle.")
    if p.bodies:
        if p.discT <= 0:
            errs.append("Disc thickness must be greater than 0.")
        if p.discGap < 0 or p.overhang < 0:
            errs.append("Disc gap and pin overhang can't be negative.")
        if p.cams and p.camD <= 0:
            errs.append("Cam diameter must be greater than 0.")
    return errs, info


# =====================================================================
# Fusion helpers
# =====================================================================
def newComponent(parent, name):
    """New sub-component; in a Part Design (single component allowed) everything goes in parent."""
    try:
        occ = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    except Exception:
        return parent
    occ.component.name = name
    return occ.component


def addCircles(sketch, centers, radius):
    for (x, y) in centers:
        sketch.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(x, y, 0), radius)


def extrude(comp, profiles, z0, height, bodyName):
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(profiles, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByReal(height)),
                         adsk.fusion.ExtentDirections.PositiveExtentDirection)
    if abs(z0) > 1e-9:
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0))
    feat = ext.add(inp)
    for k in range(feat.bodies.count):
        feat.bodies.item(k).name = bodyName if feat.bodies.count == 1 else "{} {}".format(bodyName, k + 1)
    return feat


def allProfiles(sketch):
    col = adsk.core.ObjectCollection.create()
    for k in range(sketch.profiles.count):
        col.add(sketch.profiles.item(k))
    return col


def largestProfile(sketch):
    best, bestArea = None, -1.0
    for k in range(sketch.profiles.count):
        prof = sketch.profiles.item(k)
        a = prof.areaProperties(adsk.fusion.CalculationAccuracy.LowCalculationAccuracy).area
        if a > bestArea:
            best, bestArea = prof, a
    return best


def closedProfileCurve(points):
    """Closed cubic B-spline through the profile points, as a NurbsCurve3D. Added to a sketch as a
    fixed spline this takes ~0.05 s, versus ~5 s for a fitted spline through the same points."""
    P = periodicControlPoints(points)
    cps = [adsk.core.Point3D.create(x, y, 0) for (x, y) in P[-1:] + P + P[:2]]
    knots = [float(k) for k in range(len(cps) + 4)]
    return adsk.core.NurbsCurve3D.createNonRational(cps, 3, knots, False)


def mmStr(cm):
    return "{:.3g} mm".format(cm*10)


# =====================================================================
# Builder
# =====================================================================
def buildGearbox(p, instName):
    design = adsk.fusion.Design.cast(_app.activeProduct)
    parent = design.activeComponent
    top = newComponent(parent, "{} ({}:1, {} disc{})".format(instName, p.toothNum, p.discNum, "" if p.discNum == 1 else "s"))
    if top != parent:
        top.attributes.add(INST_GROUP, "instance", instName)

    cr = profileReducer(p)
    localPts = profilePoints(cr, p.plotNum)
    pitchZ = p.discT + p.discGap
    height = stackHeight(p)
    holeR = outputHoleDia(p)/2.0
    outPos = circlePositions(p.outN, p.outPD/2.0) if p.drawOutput else []

    # --- discs ---
    for i in range(p.discNum):
        delta, center, profileRot = discLayout(p, i)
        comp = newComponent(top, "Disc {}".format(i + 1))
        sk = comp.sketches.add(comp.xYConstructionPlane)
        sk.name = "Disc {} (phase {:.0f}°, eccentric {}, clearance {})".format(i + 1, math.degrees(delta), mmStr(p.ecc), mmStr(p.clear))
        sk.isComputeDeferred = True
        sk.sketchCurves.sketchFixedSplines.addByNurbsCurve(
            closedProfileCurve(discProfilePoints(localPts, center, profileRot)))
        sk.sketchPoints.add(adsk.core.Point3D.create(center[0], center[1], 0))
        if p.drawCenter:
            addCircles(sk, [center], p.centerD/2.0)
        if p.drawOutput:
            addCircles(sk, [(x + center[0], y + center[1]) for (x, y) in outPos], holeR)
        sk.isComputeDeferred = False
        if p.bodies:
            extrude(comp, largestProfile(sk), i*pitchZ, p.discT, "Disc {}".format(i + 1))

    # --- ring pins ---
    comp = newComponent(top, "Ring pins")
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = "Ring pins (Ø{} on Ø{})".format(mmStr(p.pinD), mmStr(p.pinPD))
    sk.isComputeDeferred = True
    addCircles(sk, circlePositions(p.ringPinNum, p.pinPD/2.0), p.pinD/2.0)
    sk.isComputeDeferred = False
    if p.bodies:
        extrude(comp, allProfiles(sk), -p.overhang, height + 2*p.overhang, "Ring pin")

    # --- output pins ---
    if p.drawOutput:
        comp = newComponent(top, "Output pins")
        sk = comp.sketches.add(comp.xYConstructionPlane)
        sk.name = "Output pins (Ø{} on Ø{})".format(mmStr(p.outPinD), mmStr(p.outPD))
        sk.isComputeDeferred = True
        addCircles(sk, outPos, p.outPinD/2.0)
        sk.isComputeDeferred = False
        if p.bodies:
            extrude(comp, allProfiles(sk), -p.overhang, height + 2*p.overhang, "Output pin")

    # --- eccentric cams (one lobe per disc, at that disc's phase) ---
    if p.bodies and p.cams:
        comp = newComponent(top, "Eccentric cams")
        for i in range(p.discNum):
            delta, center, _ = discLayout(p, i)
            sk = comp.sketches.add(comp.xYConstructionPlane)
            sk.name = "Cam {} (phase {:.0f}°)".format(i + 1, math.degrees(delta))
            addCircles(sk, [center], p.camD/2.0)
            extrude(comp, sk.profiles.item(0), i*pitchZ, p.discT, "Cam {}".format(i + 1))
    return top


# =====================================================================
# Instances: each gearbox is one timeline group + its inputs stored in the design,
# so it can be reopened and rebuilt in place.
# =====================================================================
def isParametric(design):
    return design.designType == adsk.fusion.DesignTypes.ParametricDesignType


def listInstances(design):
    """Instance names that still exist in the design (oldest first)."""
    attribs = design.attributes
    names = [a.name for a in attribs.itemsByGroup(INST_GROUP)] if INST_GROUP in attribs.groupNames else []
    alive = [n for n in names if findTimelineGroup(design, n) or findOccurrence(design, n)]
    alive.sort(key=lambda n: int(n.split()[-1]) if n.split()[-1].isdigit() else 0)
    return alive


def findTimelineGroup(design, name):
    if not isParametric(design):
        return None
    groups = design.timeline.timelineGroups
    for k in range(groups.count):
        if groups.item(k).name == name:
            return groups.item(k)
    return None


def findOccurrence(design, name):
    for occ in design.rootComponent.allOccurrences:
        a = occ.component.attributes.itemByName(INST_GROUP, "instance")
        if a and a.value == name:
            return occ
    return None


def nextInstanceName(design):
    attribs = design.attributes
    used = [a.name for a in attribs.itemsByGroup(INST_GROUP)] if INST_GROUP in attribs.groupNames else []
    n = 1
    while "{} {}".format(INST_PREFIX, n) in used:
        n += 1
    return "{} {}".format(INST_PREFIX, n)


def removeInstance(design, name):
    grp = findTimelineGroup(design, name)
    if grp:
        grp.deleteMe(True)
        return
    occ = findOccurrence(design, name)
    if occ:
        occ.deleteMe()


def buildInstance(inputs, finalise):
    """Rebuild the selected instance (or a new one). finalise=True also groups the timeline
    and stores the inputs so the gearbox can be edited again later."""
    design = adsk.fusion.Design.cast(_app.activeProduct)
    target = inputs.itemById(ID_EDIT).selectedItem.name
    editing = target != NEW_ITEM
    name = target if editing else nextInstanceName(design)
    if editing:
        removeInstance(design, name)
    timeline = design.timeline if isParametric(design) else None
    start = timeline.markerPosition if timeline else 0
    buildGearbox(readParams(inputs), name)
    if not finalise:
        return
    if timeline and timeline.markerPosition - 1 > start:
        grp = timeline.timelineGroups.add(start, timeline.markerPosition - 1)
        grp.name = name
    design.attributes.add(INST_GROUP, name, json.dumps(inputValues(inputs)))
    saveLastInputs(inputs)


# =====================================================================
# UI
# =====================================================================
def getVal(inp):
    return inp.valueOne if hasattr(inp, "valueOne") else inp.value


def setVal(inp, v):
    if hasattr(inp, "valueOne"):
        inp.valueOne = v
    else:
        inp.value = v


def inputValues(inputs):
    return {id: getVal(inputs.itemById(id)) for id in SAVED_IDS}


def applyValues(inputs, values):
    for id, v in values.items():
        inp = inputs.itemById(id)
        if inp is None:
            continue
        try:
            setVal(inp, v)
        except Exception:
            pass


def readParams(inputs):
    g = lambda id: getVal(inputs.itemById(id))
    p = Params()
    p.toothNum = int(g(ID_RATIO))
    p.ringPinNum = p.toothNum + 1
    p.discNum = int(g(ID_DISC_N))
    p.ecc = g(ID_ECC)
    p.pinD = g(ID_PIN_D)
    p.pinPD = g(ID_PIN_PD)
    p.plotNum = int(g(ID_PLOT))
    p.clear = g(ID_CLEAR)
    p.drawCenter = g(ID_CH_DRAW)
    p.centerD = g(ID_CH_D)
    p.drawOutput = g(ID_OUT_DRAW)
    p.outN = int(g(ID_OUT_N))
    p.outPinD = g(ID_OUT_D)
    p.outPD = g(ID_OUT_PD)
    p.bodies = g(ID_BODIES)
    p.discT = g(ID_DISC_T)
    p.discGap = g(ID_DISC_GAP)
    p.overhang = g(ID_OVERHANG)
    p.cams = g(ID_CAMS)
    p.camD = g(ID_CAM_D)
    return p


def mmSlider(inputs, id, name, valueMm, minMm, maxMm, stepMm, tooltip=""):
    """Float slider shown in mm; values are in cm (Fusion database units)."""
    s = inputs.addFloatSliderCommandInput(id, name, "mm", minMm/10.0, maxMm/10.0, False)
    s.valueOne = valueMm/10.0
    s.spinStep = stepMm          # spinStep is in the slider's unit (mm), unlike min/max/value
    if tooltip:
        s.tooltip = tooltip
    return s


def intSlider(inputs, id, name, value, lo, hi, tooltip=""):
    s = inputs.addIntegerSliderCommandInput(id, name, lo, hi, False)
    s.valueOne = value
    if tooltip:
        s.tooltip = tooltip
    return s


def createInputs(inputs, instances, defaultTarget):
    dd = inputs.addDropDownCommandInput(ID_EDIT, "Gearbox", adsk.core.DropDownStyles.TextListDropDownStyle)
    dd.listItems.add(NEW_ITEM, defaultTarget == NEW_ITEM)
    for n in instances:
        dd.listItems.add(n, n == defaultTarget)
    dd.tooltip = "Pick a gearbox this tool made to edit it in place, or choose New gearbox."
    pv = inputs.addDropDownCommandInput(ID_PREVIEW, "Preview", adsk.core.DropDownStyles.TextListDropDownStyle)
    for k, m in enumerate(PREVIEW_MODES):
        pv.listItems.add(m, k == 0)
    pv.tooltip = "Live 3D rebuilds the bodies on every change. Live 2D only redraws the sketches, which is faster; OK still builds the bodies."

    t = inputs.addTabCommandInput(ID_TAB_MAIN, "Drive").children
    t.addImageCommandInput(ID_IMG_MAIN, "", os.path.join(HERE, "image", "cyclo_nec.png")).isFullWidth = True
    intSlider(t, ID_RATIO, "Reduction ratio", 10, 2, 60,
              "Ratio N:1. Each disc has N teeth and there are N + 1 ring pins.")
    intSlider(t, ID_DISC_N, "Number of discs", 2, 1, 8,
              "Discs are spaced 360/n degrees around the eccentric. Two or more discs balance the gearbox.")
    mmSlider(t, ID_ECC,    "Eccentric amount",        2,   0.1, 15,  0.05,
             "Offset of the disc centre from the input shaft. Bigger teeth, but more wobble.")
    mmSlider(t, ID_PIN_D,  "Ring pin diameter",       10,  1,   40,  0.1)
    mmSlider(t, ID_PIN_PD, "Ring pin pitch diameter", 80,  10,  400, 0.5,
             "Diameter of the circle through the centres of the ring pins.")
    mmSlider(t, ID_CLEAR,  "Clearance",               0.15, 0,  1,   0.01,
             "Gap between the disc teeth and ring pins, and between the output pins and disc holes. "
             "Use about 0.1-0.2 mm for 3D prints, or 0 for the exact theoretical profile.")
    intSlider(t, ID_PLOT, "Spline points per tooth", 20, 5, 80,
              "More points give a smoother profile but a slower preview. 20 is within 0.001 mm.")
    st = t.addTextBoxCommandInput(ID_STATUS, "", "", 7, True)
    st.isFullWidth = True

    t = inputs.addTabCommandInput(ID_TAB_DISC, "Holes and pins").children
    t.addImageCommandInput(ID_IMG_DISC, "", os.path.join(HERE, "image", "cyclo_opt.png")).isFullWidth = True
    g = t.addGroupCommandInput("grp_center", "Centre (bearing) hole").children
    g.addBoolValueInput(ID_CH_DRAW, "Draw centre hole", True, "", True)
    mmSlider(g, ID_CH_D, "Diameter", 16, 1, 200, 0.1, "Hole in the middle of each disc for the eccentric bearing.")
    g = t.addGroupCommandInput("grp_output", "Output pins and disc holes").children
    g.addBoolValueInput(ID_OUT_DRAW, "Draw output pins and holes", True, "", True)
    intSlider(g, ID_OUT_N, "Pin count", 8, 2, 30)
    mmSlider(g, ID_OUT_D,  "Pin diameter",        8,  1, 60,  0.1,
             "The disc holes are sized from this, the eccentric amount and the clearance.")
    mmSlider(g, ID_OUT_PD, "Pin circle diameter", 42, 5, 350, 0.5,
             "Diameter of the circle through the centres of the output pins.")

    t = inputs.addTabCommandInput(ID_TAB_3D, "3D bodies").children
    t.addBoolValueInput(ID_BODIES, "Create 3D bodies", True, "", True).tooltip = "Off: sketches only."
    mmSlider(t, ID_DISC_T,   "Disc thickness",          6,   0.5, 50, 0.1)
    mmSlider(t, ID_DISC_GAP, "Gap between discs",       0.5, 0,   10, 0.05, "Axial gap between neighbouring discs.")
    mmSlider(t, ID_OVERHANG, "Pin overhang (each end)", 2,   0,   30, 0.1, "How far the ring and output pins stick out past the disc stack.")
    t.addBoolValueInput(ID_CAMS, "Create eccentric cams", True, "", True).tooltip = "One cam per disc, each at that disc's phase."
    mmSlider(t, ID_CAM_D, "Cam diameter", 16, 1, 200, 0.1,
             "Match the bearing bore if the centre hole holds a bearing, or the centre hole if not.")


def saveLastInputs(inputs):
    try:
        _app.activeProduct.attributes.add(ATTR_GROUP, "values", json.dumps(inputValues(inputs)))
    except Exception:
        pass


def loadStoredValues(design, target):
    """Inputs of an existing instance, else the last-used inputs, else None."""
    a = None
    if target != NEW_ITEM:
        a = design.attributes.itemByName(INST_GROUP, target)
    if a is None:
        a = design.attributes.itemByName(ATTR_GROUP, "values")
    return json.loads(a.value) if a else None


def selectedInstance(design):
    """Instance owning the current selection (a body or component of a gearbox), if any."""
    sels = _ui.activeSelections
    for k in range(sels.count):
        ent = sels.item(k).entity
        occ = ent if isinstance(ent, adsk.fusion.Occurrence) else getattr(ent, "assemblyContext", None)
        while occ:
            a = occ.component.attributes.itemByName(INST_GROUP, "instance")
            if a:
                return a.value
            occ = occ.assemblyContext
    return None


def updateEnabled(inputs):
    g = inputs.itemById
    g(ID_CH_D).isEnabled = g(ID_CH_DRAW).value
    out = g(ID_OUT_DRAW).value
    for id in (ID_OUT_N, ID_OUT_D, ID_OUT_PD):
        g(id).isEnabled = out
    b = g(ID_BODIES).value
    for id in (ID_DISC_T, ID_DISC_GAP, ID_OVERHANG, ID_CAMS):
        g(id).isEnabled = b
    g(ID_CAM_D).isEnabled = b and g(ID_CAMS).value


_errorShown = False


def showError():
    """Log every error; show a message box only once per run (validate fires repeatedly,
    so showing every time would trap the user in a loop of dialogs)."""
    global _errorShown
    tb = traceback.format_exc()
    try:
        with open(ERROR_LOG, "a", encoding="utf-8") as f:
            f.write(tb + "\n")
    except Exception:
        pass
    if _ui and not _errorShown:
        _errorShown = True
        _ui.messageBox('Cycloidal gearbox hit an error. Details are saved in {}\n\n{}'.format(ERROR_LOG, tb))


class CommandCreatedHandler(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            cmd = args.command
            cmd.setDialogInitialSize(360, 680)
            for event, handler in ((cmd.execute, ExecuteHandler()), (cmd.executePreview, PreviewHandler()),
                                   (cmd.validateInputs, ValidateHandler()), (cmd.inputChanged, InputChangedHandler()),
                                   (cmd.destroy, DestroyHandler())):
                event.add(handler)
                handlers.append(handler)
            design = adsk.fusion.Design.cast(_app.activeProduct)
            instances = listInstances(design)
            target = selectedInstance(design) or (instances[-1] if instances else NEW_ITEM)
            if target not in instances:
                target = NEW_ITEM
            createInputs(cmd.commandInputs, instances, target)
            values = loadStoredValues(design, target)
            if values:
                applyValues(cmd.commandInputs, values)
        except Exception:
            showError()


class InputChangedHandler(adsk.core.InputChangedEventHandler):
    def notify(self, args):
        try:
            if args.input.id == ID_EDIT:
                inputs = args.inputs
                target = inputs.itemById(ID_EDIT).selectedItem.name
                if target != NEW_ITEM:
                    values = loadStoredValues(adsk.fusion.Design.cast(_app.activeProduct), target)
                    if values:
                        applyValues(inputs, values)
        except Exception:
            showError()


class ValidateHandler(adsk.core.ValidateInputsEventHandler):
    def notify(self, args):
        try:
            inputs = args.firingEvent.sender.commandInputs
            if inputs.itemById(ID_STATUS) is None:      # dialog failed to build
                args.areInputsValid = False
                return
            updateEnabled(inputs)
            errs, info = checkParams(readParams(inputs))
            target = inputs.itemById(ID_EDIT).selectedItem.name
            head = ["<b>Editing {}</b>".format(target)] if target != NEW_ITEM else []
            lines = head + info + ["<b>Problem:</b> " + e for e in errs]
            inputs.itemById(ID_STATUS).formattedText = "<br>".join(lines)
            args.areInputsValid = not errs
        except Exception:
            args.areInputsValid = False
            showError()


class PreviewHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            inputs = args.firingEvent.sender.commandInputs
            mode = inputs.itemById(ID_PREVIEW).selectedItem.index
            if mode == 0:            # live 3D: build for real and let OK keep this result
                buildInstance(inputs, finalise=True)
                args.isValidResult = True
            elif mode == 1:          # 2D outline: sketches only, OK rebuilds in full
                p = readParams(inputs)
                p.bodies = False
                design = adsk.fusion.Design.cast(_app.activeProduct)
                target = inputs.itemById(ID_EDIT).selectedItem.name
                if target != NEW_ITEM:
                    removeInstance(design, target)
                buildGearbox(p, target if target != NEW_ITEM else nextInstanceName(design))
        except Exception:
            showError()


class ExecuteHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            buildInstance(args.firingEvent.sender.commandInputs, finalise=True)
        except Exception:
            showError()


class DestroyHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            adsk.terminate()
        except Exception:
            showError()


def run(context):
    global _app, _ui
    try:
        _app = adsk.core.Application.get()
        _ui = _app.userInterface
        if not adsk.fusion.Design.cast(_app.activeProduct):
            _ui.messageBox("Switch to the Design workspace first.")
            return
        cmdDef = _ui.commandDefinitions.itemById(COMMAND_ID)
        if cmdDef:
            cmdDef.deleteMe()
        cmdDef = _ui.commandDefinitions.addButtonDefinition(COMMAND_ID, COMMAND_NAME, COMMAND_DESCRIPTION)
        onCreated = CommandCreatedHandler()
        cmdDef.commandCreated.add(onCreated)
        handlers.append(onCreated)
        cmdDef.execute()
        adsk.autoTerminate(False)
    except Exception:
        showError()
