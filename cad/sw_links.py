"""
US-Cut 6 link geometry (v1) -> SolidWorks macro.

Every link is modelled directly in its own Craig frame {i} (base in {B}),
so the exported mesh needs no offset in the URDF and the SolidWorks mass
properties are already expressed in {i}.

Design concept (follows the mechanical report): aluminium 6061 hubs on the
joint axes, round tubes between joints, fork (clevis) joints at J2, J3, J5,
and thin-wall housings for the harmonic-drive actuators. Actuator masses
are added afterwards as point masses (cad/import_sw.py).

Primitives (metres, link frame):
  ("cyl", axis, center, R, r_in, L)   r_in = 0 -> solid, else tube
  ("box", axis, center, size_xyz)     extruded along `axis`
Run:  python sw_links.py   -> cad/sw/build_links.bas (VBA for SolidWorks)
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "calc"))
from params import A2, D4, Z_TCP, BASE_H  # noqa: E402

WALL = 0.004  # housing wall thickness

# ------------------------------------------------------------------ geometry
H0 = 0.20 - BASE_H   # top of pedestal in {0}/{1} coords (pedestal top at 0.20 m)

LINKS = {
    # base, frame {B}
    "base": [
        ("cyl", "z", (0, 0, 0.0075), 0.110, 0.0, 0.015),              # anchor plate
        ("cyl", "z", (0, 0, 0.0925), 0.075, 0.067, 0.155),            # column tube
        ("cyl", "z", (0, 0, 0.185), 0.075, 0.075 - WALL, 0.030),      # J1 housing
        ("cyl", "z", (0, 0, 0.1955), 0.075, 0.0, 0.009),              # top cap
    ],
    # link 1 shoulder turret, frame {1} (origin = shoulder centre)
    "link1": [
        ("cyl", "z", (0, 0, H0 + 0.0075), 0.072, 0.0, 0.014),         # turret disc
        ("cyl", "z", (0, 0, -0.080), 0.050, 0.030, 0.018),            # neck
        ("box", "z", (0, 0, -0.0685), (0.12, 0.15, 0.013)),           # fork base
        ("box", "z", (0, 0.061, -0.031), (0.12, 0.016, 0.062)),       # cheek +y
        ("cyl", "y", (0, 0.061, 0), 0.060, 0.0, 0.016),               # cheek +y round end
        ("box", "z", (0, -0.061, -0.031), (0.12, 0.016, 0.062)),      # cheek -y
        ("cyl", "y", (0, -0.061, 0), 0.060, 0.0, 0.016),              # cheek -y round end
        ("cyl", "y", (0, -0.099, 0), 0.055, 0.055 - WALL, 0.060),     # J2 housing (HD-32)
        ("cyl", "y", (0, -0.1305, 0), 0.055, 0.0, 0.003),             # J2 cover
    ],
    # link 2 upper arm, frame {2} (z2 = J2 axis, x2 along the arm)
    "link2": [
        ("cyl", "z", (0, 0, 0), 0.055, 0.030, 0.090),                 # shoulder hub
        ("cyl", "x", (0.155, 0, 0), 0.035, 0.031, 0.210),             # tube 70x4
        ("box", "x", (0.275, 0, 0), (0.030, 0.070, 0.098)),           # elbow yoke
        ("box", "x", (0.320, 0, 0.043), (0.060, 0.090, 0.012)),       # elbow cheek +z
        ("cyl", "z", (A2, 0, 0.043), 0.045, 0.0, 0.012),              # round end +z
        ("box", "x", (0.320, 0, -0.043), (0.060, 0.090, 0.012)),      # elbow cheek -z
        ("cyl", "z", (A2, 0, -0.043), 0.045, 0.0, 0.012),             # round end -z
        ("cyl", "z", (A2, 0, 0.074), 0.042, 0.042 - WALL, 0.050),     # J3 housing (HD-20)
        ("cyl", "z", (A2, 0, 0.1005), 0.042, 0.0, 0.003),             # J3 cover
    ],
    # link 3 forearm, frame {3} (z3 = J3 axis, forearm along +y3 to the wrist)
    "link3": [
        ("cyl", "z", (0, 0, 0), 0.045, 0.025, 0.070),                 # elbow hub
        ("cyl", "y", (0, 0.0775, 0), 0.035, 0.035 - WALL, 0.095),     # J4 housing (HD-17)
        ("cyl", "y", (0, 0.1235, 0), 0.035, 0.025, 0.006),            # housing end cap (joins tube)
        ("cyl", "y", (0, 0.18, 0), 0.028, 0.025, 0.110),              # tube 56x3
    ],
    # link 4 wrist roll, frame {4} (z4 along the forearm, J5 axis = -y4)
    "link4": [
        ("cyl", "z", (0, 0, -0.0535), 0.036, 0.024, 0.023),           # roll housing
        ("box", "z", (0, 0, -0.038), (0.060, 0.098, 0.008)),          # fork base
        ("box", "z", (0, 0.037, -0.017), (0.060, 0.010, 0.034)),      # cheek +y
        ("cyl", "y", (0, 0.037, 0), 0.030, 0.0, 0.010),               # round end
        ("box", "z", (0, -0.037, -0.017), (0.060, 0.010, 0.034)),     # cheek -y
        ("cyl", "y", (0, -0.037, 0), 0.030, 0.0, 0.010),              # round end
        ("cyl", "y", (0, 0.062, 0), 0.028, 0.028 - WALL, 0.040),      # J5 housing (HD-17)
    ],
    # link 5 wrist pitch, frame {5} (z5 = J5 axis, tool axis z6 = +y5)
    "link5": [
        ("cyl", "z", (0, 0, 0), 0.030, 0.012, 0.060),                 # pitch hub
        ("cyl", "y", (0, 0.0475, 0), 0.025, 0.025 - WALL, 0.055),     # J6 body (HD-11)
    ],
    # link 6 flange, frame {6} (z6 = tool axis)
    "link6": [
        ("cyl", "z", (0, 0, 0.080), 0.0315, 0.007, 0.010),            # ISO 9409 flange
    ],
    # knife + grip (mass forced to the real 0.36 kg), frame {6}
    "tool": [
        ("cyl", "z", (0, 0, 0.145), 0.023, 0.0165, 0.120),            # split sleeve (clamps the knife)
        ("cyl", "z", (0, 0, 0.5 * (0.115 + Z_TCP)), 0.01675, 0.0, Z_TCP - 0.115),  # knife
    ],
}

# Actuators (motor + harmonic drive) as point masses [kg] at housing centres,
# values from the mechanical report (catalogue-order estimates).
ACTUATORS = {
    "link1": [("J2 HD-32", 2.40, (0, -0.099, 0))],
    "link2": [("J3 HD-20", 1.10, (A2, 0, 0.074))],
    "link3": [("J4 HD-17", 0.75, (0, 0.0775, 0))],
    "link4": [("J5 HD-17", 0.70, (0, 0.062, 0))],
    "link5": [("J6 HD-11", 0.30, (0, 0.0475, 0))],
}
TOOL_MASS = 0.173 + 0.187       # knife + PETG grip [kg]
RHO_AL = 2700.0


def bbox(prims):
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    ax = {"x": 0, "y": 1, "z": 2}
    for p in prims:
        c = np.array(p[2], float)
        if p[0] == "cyl":
            R, L = p[3], p[5]
            h = np.full(3, R)
            h[ax[p[1]]] = L / 2
        else:
            h = np.array(p[3], float) / 2
        lo, hi = np.minimum(lo, c - h), np.maximum(hi, c + h)
    return lo, hi


# ------------------------------------------------------------- VBA output
VBA_HEAD = r'''Option Explicit
' AUTO-GENERATED by cad/sw_links.py -- builds the US-Cut 6 links in SolidWorks.
Dim swApp As Object
Dim Part As Object
Dim PlaneFor(2) As Integer    ' axis (0=z,1=y,2=x) -> reference plane index
Dim PlaneSign(2) As Double    ' +1 if that plane's normal points along +axis
Dim AxU(2) As Integer, SgU(2) As Double   ' per plane: model axis (0=x,1=y,2=z) of sketch u
Dim AxV(2) As Integer, SgV(2) As Double   ' per plane: model axis of sketch v
Dim CurPlane As Integer
Const OUTDIR As String = "@OUTDIR@"

Sub Logm(ByVal s As String)
    Dim f As Integer
    f = FreeFile
    Open OUTDIR & "build_log.txt" For Append As #f
    Print #f, s
    Close #f
End Sub

Function N(ByVal x As Double) As String
    N = Trim(Str(x))
End Function

Function GetPlane(ByVal idx As Integer) As Object
    ' 0 = Front (XY, +Z)   1 = Top (XZ, +Y)   2 = Right (YZ, +X)
    Dim f As Object, k As Integer
    k = 0
    Set f = Part.FirstFeature
    Do While Not f Is Nothing
        If f.GetTypeName2 = "RefPlane" Then
            If k = idx Then
                Set GetPlane = f
                Exit Function
            End If
            k = k + 1
        End If
        Set f = f.GetNextFeature
    Loop
End Function

Sub SkPt(ByVal x As Double, ByVal y As Double, ByVal z As Double, ByRef u As Double, ByRef v As Double)
    Dim m(2) As Double
    m(0) = x: m(1) = y: m(2) = z
    u = SgU(CurPlane) * m(AxU(CurPlane))
    v = SgV(CurPlane) * m(AxV(CurPlane))
End Sub

Sub ProbePlanes()
    ' Measure each reference plane: extrude a tiny circle at sketch (u,v) = (10 mm, 20 mm),
    ' read where it lands in the part, then delete it.
    Dim pidx As Integer, k As Integer, f As Object, feat As Object, b As Variant
    Dim c(2) As Double, ac As Double, nAx As Integer, nSg As Double
    Dim tmpl As String
    tmpl = swApp.GetUserPreferenceStringValue(8)
    For pidx = 0 To 2
        Set Part = swApp.NewDocument(tmpl, 0, 0, 0)
        Part.ClearSelection2 True
        GetPlane(pidx).Select2 False, 0
        Part.SketchManager.InsertSketch True
        Part.SketchManager.AddToDB = True
        Part.SketchManager.CreateCircleByRadius 0.01, 0.02, 0, 0.001
        Part.SketchManager.AddToDB = False
        Part.SketchManager.InsertSketch True
        Part.ClearSelection2 True
        Set f = Part.FeatureByPositionReverse(0)
        f.Select2 False, 0
        Set feat = Part.FeatureManager.FeatureExtrusion3(True, False, False, 0, 0, 0.004, 0, _
            False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)
        b = Part.GetPartBox(True)
        nAx = -1
        For k = 0 To 2
            c(k) = (b(k) + b(k + 3)) / 2
            ac = Abs(c(k))
            If Abs(ac - 0.01) < 0.004 Then
                AxU(pidx) = k: SgU(pidx) = Sgn(c(k))
            ElseIf Abs(ac - 0.02) < 0.004 Then
                AxV(pidx) = k: SgV(pidx) = Sgn(c(k))
            Else
                nAx = k: nSg = Sgn(c(k))
            End If
        Next k
        If nAx >= 0 Then
            PlaneFor(2 - nAx) = pidx
            PlaneSign(2 - nAx) = nSg
        End If
        Logm "  plane " & pidx & ": u=" & AxU(pidx) & "/" & N(SgU(pidx)) & " v=" & AxV(pidx) & "/" & N(SgV(pidx)) & " n=" & nAx & "/" & N(nSg) & "  box " & N(c(0)) & " " & N(c(1)) & " " & N(c(2))
        swApp.CloseDoc Part.GetTitle
    Next pidx
End Sub

Sub BeginSk(ByVal axisIdx As Integer)
    CurPlane = PlaneFor(axisIdx)
    Part.ClearSelection2 True
    GetPlane(PlaneFor(axisIdx)).Select2 False, 0
    Part.SketchManager.InsertSketch True
    Part.SketchManager.AddToDB = True
End Sub

Sub EndExtrude(ByVal s0 As Double, ByVal s1 As Double, ByVal tag As String)
    Dim f As Object, feat As Object
    Dim t0 As Integer, off As Double, flipOff As Boolean
    Part.SketchManager.AddToDB = False
    Part.SketchManager.InsertSketch True
    Part.ClearSelection2 True
    Set f = Part.FeatureByPositionReverse(0)
    f.Select2 False, 0
    If Abs(s0) < 0.0000001 Then
        t0 = 0: off = 0: flipOff = False
    Else
        t0 = 3: off = Abs(s0): flipOff = (s0 < 0)
    End If
    Set feat = Part.FeatureManager.FeatureExtrusion3(True, False, False, 0, 0, s1 - s0, 0, _
        False, False, False, False, 0, 0, False, False, False, False, True, True, True, t0, off, flipOff)
    If feat Is Nothing Then Logm "  EXTRUDE FAILED: " & tag Else Logm "  ok " & tag
End Sub

' axis: 0 = z, 1 = y, 2 = x ; a = axial coordinate index (2,1,0)
Sub Cyl(ByVal axisIdx As Integer, ByVal cx As Double, ByVal cy As Double, ByVal cz As Double, ByVal R As Double, ByVal rin As Double, ByVal L As Double, ByVal tag As String)
    Dim u As Double, v As Double, s As Double
    BeginSk axisIdx
    Select Case axisIdx
        Case 0: SkPt cx, cy, 0, u, v: s = cz
        Case 1: SkPt cx, 0, cz, u, v: s = cy
        Case 2: SkPt 0, cy, cz, u, v: s = cx
    End Select
    Part.SketchManager.CreateCircleByRadius u, v, 0, R
    If rin > 0 Then Part.SketchManager.CreateCircleByRadius u, v, 0, rin
    Ext axisIdx, s, L, tag
End Sub

Sub Ext(ByVal axisIdx As Integer, ByVal s As Double, ByVal L As Double, ByVal tag As String)
    If PlaneSign(axisIdx) > 0 Then
        EndExtrude s - L / 2, s + L / 2, tag
    Else
        EndExtrude -s - L / 2, -s + L / 2, tag
    End If
End Sub

Sub Box(ByVal axisIdx As Integer, ByVal cx As Double, ByVal cy As Double, ByVal cz As Double, ByVal sx As Double, ByVal sy As Double, ByVal sz As Double, ByVal tag As String)
    Dim u1 As Double, v1 As Double, u2 As Double, v2 As Double, s As Double, L As Double
    BeginSk axisIdx
    Select Case axisIdx
        Case 0
            SkPt cx - sx / 2, cy - sy / 2, 0, u1, v1: SkPt cx + sx / 2, cy + sy / 2, 0, u2, v2: s = cz: L = sz
        Case 1
            SkPt cx - sx / 2, 0, cz - sz / 2, u1, v1: SkPt cx + sx / 2, 0, cz + sz / 2, u2, v2: s = cy: L = sy
        Case 2
            SkPt 0, cy - sy / 2, cz - sz / 2, u1, v1: SkPt 0, cy + sy / 2, cz + sz / 2, u2, v2: s = cx: L = sx
    End Select
    Part.SketchManager.CreateLine u1, v1, 0, u2, v1, 0
    Part.SketchManager.CreateLine u2, v1, 0, u2, v2, 0
    Part.SketchManager.CreateLine u2, v2, 0, u1, v2, 0
    Part.SketchManager.CreateLine u1, v2, 0, u1, v1, 0
    Ext axisIdx, s, L, tag
End Sub

Sub NewPart(ByVal nm As String)
    Dim tmpl As String
    tmpl = swApp.GetUserPreferenceStringValue(8)
    Set Part = swApp.NewDocument(tmpl, 0, 0, 0)
    If Part Is Nothing Then Logm "NewDocument FAILED, template=" & tmpl
    Logm "PART " & nm
End Sub

Sub FinishPart(ByVal nm As String)
    Dim mp As Object, c As Variant, I As Variant, b As Variant, e As Long, k As Integer, s As String
    Part.ViewZoomtofit2
    Set mp = Part.Extension.CreateMassProperty
    mp.UseSystemUnits = True
    c = mp.CenterOfMass
    I = mp.GetMomentOfInertia(0)
    b = Part.GetPartBox(True)
    s = "MP," & nm & "," & N(mp.Volume) & "," & N(mp.Density) & "," & N(mp.Mass) & "," & N(CDbl(c(0))) & "," & N(CDbl(c(1))) & "," & N(CDbl(c(2)))
    For k = 0 To 8
        s = s & "," & N(CDbl(I(k)))
    Next k
    For k = 0 To 5
        s = s & "," & N(CDbl(b(k)))
    Next k
    Logm s
    e = Part.SaveAs3(OUTDIR & nm & ".SLDPRT", 0, 2)
    e = Part.SaveAs3(OUTDIR & nm & ".STEP", 0, 2)
    e = Part.SaveAs3(OUTDIR & nm & ".STL", 0, 2)
    swApp.CloseDoc Part.GetTitle
End Sub

Sub main()
    On Error GoTo fail
    Set swApp = Application.SldWorks
    On Error Resume Next
    Kill OUTDIR & "build_log.txt"
    On Error GoTo fail
    Logm "=== build start " & Now
    ProbePlanes
'''

VBA_TAIL = r'''    Logm "=== build done " & Now
    Exit Sub
fail:
    Logm "ERROR " & Err.Number & ": " & Err.Description
End Sub
'''


def vba_for(name, prims):
    ax = {"z": 0, "y": 1, "x": 2}
    out = [f"    NewPart \"{name}\""]
    for k, p in enumerate(prims):
        tag = f"{name}#{k}"
        if p[0] == "cyl":
            _, a, c, R, rin, L = p
            out.append(f"    Cyl {ax[a]}, {c[0]!r}, {c[1]!r}, {c[2]!r}, {R!r}, {rin!r}, {L!r}, \"{tag}\"")
        else:
            _, a, c, s = p
            out.append(f"    Box {ax[a]}, {c[0]!r}, {c[1]!r}, {c[2]!r}, {s[0]!r}, {s[1]!r}, {s[2]!r}, \"{tag}\"")
    out.append(f"    FinishPart \"{name}\"")
    return "\n".join(out) + "\n"


def main(outdir_windows=r"C:\Users\matul\Documents\ROBOTICS_PROJECT\uscut6-robot\cad\sw" + "\\"):
    os.makedirs(os.path.join(HERE, "sw"), exist_ok=True)
    body = "".join(vba_for(n, p) for n, p in LINKS.items())
    vba = VBA_HEAD.replace("@OUTDIR@", outdir_windows) + body + VBA_TAIL
    vba = vba.replace("\n", "\r\n")
    path = os.path.join(HERE, "sw", "build_links.bas")
    with open(path, "w", newline="") as fh:
        fh.write('Attribute VB_Name = "BuildLinks"\r\n' + vba)
    print("wrote", path)
    for n, p in LINKS.items():
        lo, hi = bbox(p)
        print(f"  {n:6s} bbox lo {np.round(lo, 4)} hi {np.round(hi, 4)}")


if __name__ == "__main__":
    main()
