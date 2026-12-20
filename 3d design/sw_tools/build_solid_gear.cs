// Build a 100% native SolidWorks parametric solid duplicate of claw_gear.SLDPRT
// Exact measured parameters from claw_gear.SLDPRT:
//   - Helical gear: 15 teeth, face width = 10.000 mm, total twist = +19.800 deg (RH helix, beta = 15 deg)
//   - OD = 17.529 mm (rTip = 8.7644 mm), Root D = 13.029 mm (rRoot = 6.5144 mm)
//   - Internal bore (Z=0..10mm): D=5.50mm (0..4.023), domed transition (4.023..6.0), D=2.10mm (6.0..7.0), D=4.75mm (7.0..10.0)

string outPartPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\claw_gear_solid.SLDPRT";
string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";

string template = sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplatePart);
if (string.IsNullOrEmpty(template)) return "Error: No default part template configured in SolidWorks.";

IModelDoc2 pdoc = (IModelDoc2)sw.NewDocument(template, 0, 0, 0);
if (pdoc == null) return "Error: Failed to create new part document.";

ISketchManager skMgr = pdoc.SketchManager;
IFeatureManager featMgr = pdoc.FeatureManager;
IModelDocExtension ext = pdoc.Extension;

// Turn off grid/snapping during programmatic sketching
skMgr.AddToDB = true;
skMgr.DisplayWhenAdded = false;

// --- 1. SKETCH 1: 15-tooth exact gear profile on Front Plane (XY, Z=0) ---
bool selOk = ext.SelectByID2("Front Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
if (!selOk) return "Error: Could not select Front Plane.";
skMgr.InsertSketch(true);

// Measured half-tooth profile points (angle in deg relative to tooth center, radius in mm)
// From STL at Z=0: tooth center is at 23.199 deg (or -0.801 deg).
// Relative to tooth center (0 deg):
//   Tip half-width:  0.000 -> 2.868 deg at r = 8.7644 mm
//   Involute flank:
//     2.868 deg, r = 8.7644
//     4.545 deg, r = 8.3028
//     5.674 deg, r = 7.9117
//     6.022 deg, r = 7.7528
//     6.235 deg, r = 7.6259
//     6.332 deg, r = 7.5385
//     6.351 deg, r = 7.5002
//   Radial root transition:
//     6.351 deg, r = 6.5144
//   Root arc to mid-space:
//     12.000 deg, r = 6.5144 (exact midpoint between teeth, 24/2 = 12 deg)

double[] halfAngDeg = { 2.868, 4.545, 5.674, 6.022, 6.235, 6.332, 6.351, 6.351 };
double[] halfRadMm  = { 8.7644, 8.3028, 7.9117, 7.7528, 7.6259, 7.5385, 7.5002, 6.5144 };

int numTeeth = 15;
double pitchDeg = 360.0 / numTeeth; // 24.0 deg
double rTip = 8.7644 / 1000.0;      // meters
double rRoot = 6.5144 / 1000.0;     // meters

// Build closed 15-tooth profile using exact arcs (tip & root) + polylines/splines (flanks)
for (int i = 0; i < numTeeth; i++)
{
    double cDeg = i * pitchDeg;

    // Right flank: from +2.868 deg down to +6.351 deg (rTip -> rRoot)
    for (int k = 0; k < halfAngDeg.Length - 1; k++)
    {
        double a1 = (cDeg + halfAngDeg[k]) * Math.PI / 180.0;
        double a2 = (cDeg + halfAngDeg[k + 1]) * Math.PI / 180.0;
        double r1 = halfRadMm[k] / 1000.0;
        double r2 = halfRadMm[k + 1] / 1000.0;
        skMgr.CreateLine(r1 * Math.Cos(a1), r1 * Math.Sin(a1), 0, r2 * Math.Cos(a2), r2 * Math.Sin(a2), 0);
    }

    // Root arc: from cDeg + 6.351 deg to (cDeg + 24) - 6.351 deg at rRoot (CCW, dir = 1)
    double ra1 = (cDeg + halfAngDeg[halfAngDeg.Length - 1]) * Math.PI / 180.0;
    double ra2 = (cDeg + pitchDeg - halfAngDeg[halfAngDeg.Length - 1]) * Math.PI / 180.0;
    skMgr.CreateArc(0, 0, 0, rRoot * Math.Cos(ra1), rRoot * Math.Sin(ra1), 0, rRoot * Math.Cos(ra2), rRoot * Math.Sin(ra2), 0, 1);

    // Left flank of NEXT tooth: from (cDeg + 24) - 6.351 deg up to (cDeg + 24) - 2.868 deg (rRoot -> rTip)
    double nextCDeg = (i + 1) * pitchDeg;
    for (int k = halfAngDeg.Length - 1; k > 0; k--)
    {
        double a1 = (nextCDeg - halfAngDeg[k]) * Math.PI / 180.0;
        double a2 = (nextCDeg - halfAngDeg[k - 1]) * Math.PI / 180.0;
        double r1 = halfRadMm[k] / 1000.0;
        double r2 = halfRadMm[k - 1] / 1000.0;
        skMgr.CreateLine(r1 * Math.Cos(a1), r1 * Math.Sin(a1), 0, r2 * Math.Cos(a2), r2 * Math.Sin(a2), 0);
    }

    // Tip arc of NEXT tooth: from nextCDeg - 2.868 deg to nextCDeg + 2.868 deg at rTip (CCW, dir = 1)
    double ta1 = (nextCDeg - halfAngDeg[0]) * Math.PI / 180.0;
    double ta2 = (nextCDeg + halfAngDeg[0]) * Math.PI / 180.0;
    skMgr.CreateArc(0, 0, 0, rTip * Math.Cos(ta1), rTip * Math.Sin(ta1), 0, rTip * Math.Cos(ta2), rTip * Math.Sin(ta2), 0, 1);
}

skMgr.InsertSketch(true); // Exit Sketch1
IFeature skProfile = (IFeature)pdoc.GetActiveSketch2();
pdoc.ClearSelection2(true);

// --- 2. SKETCH 2: Straight 10.000 mm sweep path along +Z on Right Plane ---
selOk = ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
if (!selOk) return "Error: Could not select Right Plane.";
skMgr.InsertSketch(true);
// On Right Plane (YZ), sketch X is -Z (or +Z) and sketch Y is Y. Let's use 3D sketch so axis is guaranteed exact +Z!
skMgr.InsertSketch(true); // exit empty Right Plane sketch

skMgr.Insert3DSketch(true);
skMgr.CreateLine(0, 0, 0, 0, 0, 0.010); // Exact 10.000 mm along +Z
skMgr.Insert3DSketch(true); // Exit 3D Sketch

skMgr.AddToDB = false;
skMgr.DisplayWhenAdded = true;

// --- 3. SWEPT BOSS with Constant Twist Along Path (+19.800 deg) ---
pdoc.ClearSelection2(true);
bool s1 = ext.SelectByID2("Sketch1", "SKETCH", 0, 0, 0, false, 1, null, 0); // Mark 1 = Profile
bool s2 = ext.SelectByID2("3DSketch1", "SKETCH", 0, 0, 0, true, 4, null, 0); // Mark 4 = Path
if (!s1 || !s2) return "Error: Failed to select Sweep profile/path (s1=" + s1 + ", s2=" + s2 + ")";

ISweepFeatureData swData = (ISweepFeatureData)featMgr.CreateDefinition((int)swFeatureNameID_e.swFmSweep);
swData.TwistControlType = (int)swTwistControlType_e.swTwistControlConstantTwistAlongPath;
swData.D1ReverseTwistDir = false;
swData.SetTwistAngle(19.800 * Math.PI / 180.0); // +19.800 deg over 10mm
swData.PathAlignmentType = (int)swTangencyType_e.swTangencyNone;
swData.Merge = true;

IFeature sweepFeat = (IFeature)featMgr.CreateFeature(swData);
if (sweepFeat == null) return "Error: Swept Boss feature failed to create.";

// --- 4. REVOLVED CUT: Exact internal servo bore + dome + screw counterbore ---
// Profile on Top Plane (XZ plane: sketch X = X, sketch Y = -Z) or Right Plane (YZ plane: sketch X = -Z, sketch Y = Y)
// Let's check Right Plane orientation by creating a 2D sketch on Top Plane and using Transform, OR even simpler:
// On Right Plane: model Z = -sketchX, model Y = sketchY. Wait: let's verify via Sketch.ModelToSketchTransform!
pdoc.ClearSelection2(true);
ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
skMgr.InsertSketch(true);
ISketch revSk = (ISketch)pdoc.GetActiveSketch2();
IMathTransform m2s = (IMathTransform)revSk.ModelToSketchTransform;
IMathUtility mathUtil = (IMathUtility)sw.GetMathUtility();

Func<double, double, double[]> toSk = (rMm, zMm) => {
    IMathPoint mp = (IMathPoint)mathUtil.CreatePoint(new double[] { 0.0, rMm / 1000.0, zMm / 1000.0 });
    IMathPoint sp = (IMathPoint)mp.MultiplyTransform(m2s);
    double[] d = (double[])sp.ArrayData;
    return new double[] { d[0], d[1] };
};

skMgr.AddToDB = true;
skMgr.DisplayWhenAdded = false;

// Axis of revolution: Z from -1mm to +11mm at r=0 (centerline)
double[] ax0 = toSk(0, -1.0);
double[] ax1 = toSk(0, 11.0);
ISketchSegment axisSeg = skMgr.CreateCenterLine(ax0[0], ax0[1], 0, ax1[0], ax1[1], 0);

// Bore profile points (r in mm, z in mm), extending slightly past Z=0 and Z=10 for clean cut
double[,] borePts = new double[,] {
    { 0.0,   -0.5   },
    { 2.750, -0.5   },
    { 2.750,  4.023 },
    { 2.690,  4.492 },
    { 2.530,  4.934 },
    { 2.270,  5.326 },
    { 1.920,  5.646 },
    { 1.510,  5.875 },
    { 1.050,  6.000 },
    { 1.050,  7.000 },
    { 2.375,  7.000 },
    { 2.375, 10.5   },
    { 0.0,   10.5   }
};

int nBore = borePts.GetLength(0);
for (int i = 0; i < nBore; i++)
{
    int j = (i + 1) % nBore;
    double[] p1 = toSk(borePts[i, 0], borePts[i, 1]);
    double[] p2 = toSk(borePts[j, 0], borePts[j, 1]);
    skMgr.CreateLine(p1[0], p1[1], 0, p2[0], p2[1], 0);
}

skMgr.AddToDB = false;
skMgr.DisplayWhenAdded = true;
skMgr.InsertSketch(true); // Exit revolve sketch

// Select the sketch and revolve cut 360 deg
pdoc.ClearSelection2(true);
IFeature lastFeat = (IFeature)pdoc.Extension.GetLastFeatureAdded();
lastFeat.Select2(false, 0);
IFeature revCut = featMgr.FeatureRevolve2(
    true,   // SingleDir
    true,   // IsSolid
    false,  // IsThin
    true,   // IsCut
    false,  // ReverseDir
    false,  // BothDirectionUpToSameEntity
    (int)swEndConditions_e.swEndCondBlind,
    0,
    2.0 * Math.PI, // 360 deg
    0,
    false, false, 0, 0, 0, 0, 0, true, true, true
);
if (revCut == null) return "Error: Revolved Cut failed to create.";

pdoc.ForceRebuild3(false);

// Verify solid body count & bounding box
IPartDoc part = (IPartDoc)pdoc;
object solidBodies = part.GetBodies2((int)swBodyType_e.swSolidBody, false);
object sheetBodies = part.GetBodies2((int)swBodyType_e.swSheetBody, false);
int nSolid = solidBodies == null ? 0 : ((object[])solidBodies).Length;
int nSheet = sheetBodies == null ? 0 : ((object[])sheetBodies).Length;
double[] pbox = (double[])part.GetPartBox(true);

int errors = 0, warnings = 0;
bool saveOk = pdoc.Extension.SaveAs(outPartPath, (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

// Save comparison screenshots
pdoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
pdoc.ViewZoomtofit2();
pdoc.Extension.SaveAs(Path.Combine(outDir, "solid_gear_iso.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

pdoc.ShowNamedView2("*Top", (int)swStandardViews_e.swTopView);
pdoc.ViewZoomtofit2();
pdoc.Extension.SaveAs(Path.Combine(outDir, "solid_gear_top.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

pdoc.ShowNamedView2("*Front", (int)swStandardViews_e.swFrontView);
pdoc.ViewZoomtofit2();
pdoc.Extension.SaveAs(Path.Combine(outDir, "solid_gear_front.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

StringBuilder sb = new StringBuilder();
sb.AppendLine("Created: " + outPartPath + " (saveOk=" + saveOk + ", errors=" + errors + ", warnings=" + warnings + ")");
sb.AppendLine("SolidBodies: " + nSolid + " | SheetBodies: " + nSheet);
if (solidBodies != null)
{
    foreach (object bObj in (object[])solidBodies)
    {
        IBody2 b = (IBody2)bObj;
        sb.AppendLine("  Body '" + b.Name + "' IsMesh=" + b.IsMeshBody() + " Faces=" + b.GetFaceCount());
    }
}
if (pbox != null && pbox.Length == 6)
{
    sb.AppendLine(string.Format("PartBox(mm): [{0:F3}, {1:F3}, {2:F3}] to [{3:F3}, {4:F3}, {5:F3}] | Size: X={6:F3}, Y={7:F3}, Z={8:F3}",
        pbox[0]*1000, pbox[1]*1000, pbox[2]*1000,
        pbox[3]*1000, pbox[4]*1000, pbox[5]*1000,
        (pbox[3]-pbox[0])*1000, (pbox[4]-pbox[1])*1000, (pbox[5]-pbox[2])*1000));
}
return sb.ToString();
