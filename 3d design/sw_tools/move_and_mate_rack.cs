try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4_solid_gear.SLDASM";
    string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";
    int errs = 0, warns = 0;
    IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);
    IAssemblyDoc assy = (IAssemblyDoc)adoc;

    IComponent2 part3 = null, claw = null, gear = null, servo = null;
    foreach (object cObj in (object[])assy.GetComponents(false))
    {
        IComponent2 c = (IComponent2)cObj;
        if (c.Name2 == "Part3-1") part3 = c;
        if (c.Name2 == "claw-1") claw = c;
        if (c.Name2 == "claw_gear_solid-1") gear = c;
        if (c.Name2 == "SG90 - Micro Servo 9g - Tower Pro.1-3") servo = c;
    }

    // 1. Set D1@Sketch16 in Part3.SLDPRT to 13.800 mm (3.8 mm backwards from original 10.0 mm)
    IModelDoc2 p3doc = (IModelDoc2)part3.GetModelDoc2();
    IDimension dimSlot = (IDimension)p3doc.Parameter("D1@Sketch16");
    dimSlot.SetSystemValue3(0.0138, (int)swSetValueInConfiguration_e.swSetValue_InThisConfiguration, null);
    p3doc.ForceRebuild3(false);
    p3doc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errs, ref warns);
    adoc.ForceRebuild3(false);

    StringBuilder sb = new StringBuilder();
    sb.AppendLine("D1@Sketch16 set to 13.800 mm.");

    // Helper: count claw-gear interference volume
    Func<double> getClawGearInterference = () => {
        IInterferenceDetectionMgr idm = (IInterferenceDetectionMgr)assy.InterferenceDetectionManager;
        idm.TreatCoincidenceAsInterference = false;
        idm.CreateFastenersFolder = false;
        object[] interfs = idm.GetInterferences() as object[];
        double vol = 0.0;
        if (interfs != null)
        {
            foreach (object iObj in interfs)
            {
                IInterference inf = (IInterference)iObj;
                object[] icomps = inf.Components as object[];
                if (icomps == null) continue;
                bool hasClaw = false, hasGear = false;
                foreach (object cObj in icomps)
                {
                    string n = ((IComponent2)cObj).Name2;
                    if (n == "claw-1") hasClaw = true;
                    if (n == "claw_gear_solid-1") hasGear = true;
                }
                if (hasClaw && hasGear) vol += inf.Volume * 1e9;
            }
        }
        idm.Done();
        return vol;
    };

    // 2. Find best rotational phase of claw_gear_solid-1 around Y axis (at gear center) for minimal/zero interference
    IMathUtility mu = (IMathUtility)sw.GetMathUtility();
    double[] gBox = gear.GetBox(false, false) as double[];
    double gx = (gBox[0] + gBox[3]) / 2.0;
    double gy = (gBox[1] + gBox[4]) / 2.0;
    double gz = (gBox[2] + gBox[5]) / 2.0;

    double bestVol = getClawGearInterference();
    double bestDeg = 0.0;
    IMathTransform origXform = gear.Transform2;
    if (bestVol > 0.05)
    {
        for (int step = 1; step <= 12; step++)
        {
            double angRad = (step * 2.0) * Math.PI / 180.0;
            // Rotate gear around Y axis passing through (gx, gy, gz)
            IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { gx, gy, gz });
            IMathVector vec = (IMathVector)mu.CreateVector(new double[] { 0.0, 1.0, 0.0 });
            IMathTransform rot = (IMathTransform)mu.CreateTransformRotateAxis(pt, vec, angRad);
            gear.Transform2 = (MathTransform)origXform.Multiply(rot);
            adoc.ForceRebuild3(false);
            double v = getClawGearInterference();
            if (v < bestVol) { bestVol = v; bestDeg = step * 2.0; }
            if (v < 0.01) break;
        }
        // Apply best angle
        if (bestDeg > 0)
        {
            IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { gx, gy, gz });
            IMathVector vec = (IMathVector)mu.CreateVector(new double[] { 0.0, 1.0, 0.0 });
            IMathTransform rot = (IMathTransform)mu.CreateTransformRotateAxis(pt, vec, bestDeg * Math.PI / 180.0);
            gear.Transform2 = (MathTransform)origXform.Multiply(rot);
            adoc.ForceRebuild3(false);
        }
    }
    sb.AppendLine(string.Format("Best gear phase: +{0:F1} deg -> Claw-Gear Interference = {1:F4} mm^3", bestDeg, getClawGearInterference()));

    // 3. Add Rack and Pinion Mate between claw-1 (linear edge along sliding dir) and claw_gear_solid-1 (cylindrical face)
    // Find longest linear edge on claw-1 aligned with (0.995, 0, -0.102)
    IEdge rackEdge = null;
    double bestLen = 0.0;
    IMathTransform clawXform = claw.Transform2;
    IPartDoc clawPart = (IPartDoc)claw.GetModelDoc2();
    foreach (object bObj in (object[])clawPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        IBody2 b = (IBody2)bObj;
        foreach (object eObj in (object[])b.GetEdges())
        {
            IEdge e = (IEdge)eObj;
            ICurve c = (ICurve)e.GetCurve();
            if (c != null && c.IsLine())
            {
                double[] lp = c.LineParams as double[]; // [px,py,pz, dx,dy,dz]
                if (lp == null) continue;
                IMathVector dv = (IMathVector)mu.CreateVector(new double[] { lp[3], lp[4], lp[5] });
                dv = (IMathVector)dv.MultiplyTransform(clawXform);
                double[] nd = (double[])dv.ArrayData;
                // Sliding direction is roughly along X (|nd[0]| > 0.95)
                if (Math.Abs(nd[0]) > 0.95)
                {
                    double[] cp2 = (double[])e.GetCurveParams2();
                    double len = c.GetLength3(cp2[6], cp2[7]);
                    if (len > bestLen)
                    {
                        bestLen = len;
                        rackEdge = (IEdge)claw.GetCorrespondingEntity(e);
                    }
                }
            }
        }
    }

    // Find cylindrical bore face on claw_gear_solid-1 (r = 2.750 mm)
    IFace2 pinionFace = null;
    IPartDoc gPart = (IPartDoc)gear.GetModelDoc2();
    foreach (object bObj in (object[])gPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        IBody2 b = (IBody2)bObj;
        foreach (object fObj in (object[])b.GetFaces())
        {
            IFace2 f = (IFace2)fObj;
            ISurface s = (ISurface)f.GetSurface();
            if (s != null && s.IsCylinder())
            {
                double[] cp = s.CylinderParams as double[];
                if (cp != null && Math.Abs(cp[6]*1000.0 - 2.750) < 0.02)
                {
                    pinionFace = (IFace2)gear.GetCorrespondingEntity(f);
                    break;
                }
            }
        }
    }

    sb.AppendLine(string.Format("RackEdge={0} (len={1:F2}mm), PinionFace={2}", rackEdge != null, bestLen*1000, pinionFace != null));

    if (rackEdge != null && pinionFace != null)
    {
        // Remove any existing RackPinion mate first
        IFeature feat = (IFeature)adoc.FirstFeature();
        while (feat != null)
        {
            if (feat.GetTypeName2() == "MateGroup")
            {
                IFeature sub = (IFeature)feat.GetFirstSubFeature();
                while (sub != null)
                {
                    IFeature nextSub = (IFeature)sub.GetNextSubFeature();
                    if (sub.GetTypeName2() == "MateRackPinion")
                    {
                        sub.Select2(false, 0);
                        adoc.EditDelete();
                    }
                    sub = nextSub;
                }
            }
            feat = (IFeature)feat.GetNextFeature();
        }

        IRackPinionMateFeatureData rpData = (IRackPinionMateFeatureData)assy.CreateMateData((int)swMateType_e.swMateRACKPINION);
        rpData.DiameterType = 0; // Pitch Diameter
        rpData.DiameterVal = 0.015529; // 15.529 mm pitch diameter (15 teeth, m_n=1.0, beta=15 deg)
        rpData.Reverse = false;
        rpData.set_EntitiesToMate((int)swRackPinionMateEntityType_e.swRackPinionMateEntityType_Rack, rackEdge);
        rpData.set_EntitiesToMate((int)swRackPinionMateEntityType_e.swRackPinionMateEntityType_Pinion, pinionFace);
        IFeature rpMate = (IFeature)assy.CreateMate(rpData);
        sb.AppendLine("RackPinionMate created: " + (rpMate != null ? rpMate.Name : "NULL"));
    }

    adoc.ForceRebuild3(false);
    bool saveOk = adoc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errs, ref warns);
    sb.AppendLine("Saved Assem4_solid_gear.SLDASM: " + saveOk + " (errs=" + errs + ", warns=" + warns + ")");

    // Capture final bottom view
    adoc.ShowNamedView2("*Bottom", (int)swStandardViews_e.swBottomView);
    servo.Select4(false, null, false);
    gear.Select4(true, null, false);
    claw.Select4(true, null, false);
    adoc.ViewZoomToSelection();
    adoc.ClearSelection2(true);
    adoc.Extension.SaveAs(Path.Combine(outDir, "assem4_mesh_final.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    // Close all documents cleanly so no lock files remain
    sw.CloseAllDocuments(true);
    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
