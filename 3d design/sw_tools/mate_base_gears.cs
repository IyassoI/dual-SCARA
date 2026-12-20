try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\MainAssem.SLDASM";
    string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";
    int errs = 0, warns = 0;
    IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    if (adoc == null) return "Failed to open MainAssem.SLDASM";
    sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);
    IAssemblyDoc assy = (IAssemblyDoc)adoc;
    IMathUtility mu = (IMathUtility)sw.GetMathUtility();

    IComponent2 baseComp = null, pinionComp = null, stepperBody = null, stepperShaft = null;
    foreach (object cObj in (object[])assy.GetComponents(false))
    {
        IComponent2 c = (IComponent2)cObj;
        if (c.Name2 == "base-1") baseComp = c;
        if (c.Name2 == "Part4.2-1") pinionComp = c;
        if (c.Name2 == "Stepper body-1") stepperBody = c;
        if (c.Name2 == "steppershaft-1") stepperShaft = c;
    }

    StringBuilder sb = new StringBuilder();

    // 1. Shift Stepper body-1 radially outward from base-1 center so center distance = 143.30 mm (0.30 mm tip-to-root clearance)
    double[] bBox = baseComp.GetBox(false, false) as double[];
    double[] pBox = pinionComp.GetBox(false, false) as double[];
    double bx = (bBox[0] + bBox[3]) / 2.0, bz = (bBox[2] + bBox[5]) / 2.0;
    double px = (pBox[0] + pBox[3]) / 2.0, pz = (pBox[2] + pBox[5]) / 2.0;
    double dx = px - bx, dz = pz - bz;
    double curDist = Math.Sqrt(dx * dx + dz * dz);
    double targetDist = 0.14330; // 143.30 mm
    double delta = targetDist - curDist;

    if (Math.Abs(delta) > 0.00005)
    {
        double ux = dx / curDist, uz = dz / curDist;
        adoc.ClearSelection2(true);
        stepperBody.Select4(false, null, false);
        assy.UnfixComponent();
        IMathTransform sXf = stepperBody.Transform2;
        double[] arr = (double[])sXf.ArrayData;
        arr[9]  += ux * delta;
        arr[11] += uz * delta;
        sXf.ArrayData = arr;
        stepperBody.Transform2 = (MathTransform)sXf;
        adoc.ClearSelection2(true);
        stepperBody.Select4(false, null, false);
        assy.FixComponent();
        adoc.ClearSelection2(true);
        adoc.ForceRebuild3(false);
    }

    // Re-measure center distance
    pBox = pinionComp.GetBox(false, false) as double[];
    px = (pBox[0] + pBox[3]) / 2.0; pz = (pBox[2] + pBox[5]) / 2.0;
    double newDist = Math.Sqrt((px - bx) * (px - bx) + (pz - bz) * (pz - bz));
    sb.AppendLine(string.Format("Center distance: {0:F3} mm -> {1:F3} mm", curDist * 1000, newDist * 1000));

    // Helper: interference volume between base-1 and Part4.2-1
    Func<double> getGearInterf = () => {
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
                bool hb = false, hp = false;
                foreach (object cObj in icomps)
                {
                    string n = ((IComponent2)cObj).Name2;
                    if (n == "base-1") hb = true;
                    if (n == "Part4.2-1") hp = true;
                }
                if (hb && hp) vol += inf.Volume * 1e9;
            }
        }
        idm.Done();
        return vol;
    };

    // 2. Align tooth phase by rotating steppershaft-1 around its Y axis at (px, py, pz)
    double py = (pBox[1] + pBox[4]) / 2.0;
    double bestVol = getGearInterf();
    double bestDeg = 0.0;
    IMathTransform origShaftXf = stepperShaft.Transform2;
    if (bestVol > 0.001)
    {
        for (int step = 1; step <= 17; step++)
        {
            double angRad = (step * 1.0) * Math.PI / 180.0;
            IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { px, py, pz });
            IMathVector vec = (IMathVector)mu.CreateVector(new double[] { 0.0, 1.0, 0.0 });
            IMathTransform rot = (IMathTransform)mu.CreateTransformRotateAxis(pt, vec, angRad);
            stepperShaft.Transform2 = (MathTransform)origShaftXf.Multiply(rot);
            adoc.ForceRebuild3(false);
            double v = getGearInterf();
            if (v < bestVol) { bestVol = v; bestDeg = step * 1.0; }
            if (v < 0.0001) break;
        }
        if (bestDeg > 0)
        {
            IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { px, py, pz });
            IMathVector vec = (IMathVector)mu.CreateVector(new double[] { 0.0, 1.0, 0.0 });
            IMathTransform rot = (IMathTransform)mu.CreateTransformRotateAxis(pt, vec, bestDeg * Math.PI / 180.0);
            stepperShaft.Transform2 = (MathTransform)origShaftXf.Multiply(rot);
            adoc.ForceRebuild3(false);
        }
    }
    sb.AppendLine(string.Format("Best tooth phase: +{0:F1} deg -> Interference = {1:F4} mm^3", bestDeg, getGearInterf()));

    // 3. Find cylindrical faces for Gear Mate:
    //    base-1: r = 120.000 mm cylinder
    //    Part4.2-1: r = 21.000 mm cylinder
    IFace2 baseCyl = null, pinionCyl = null;
    IPartDoc bPart = (IPartDoc)baseComp.GetModelDoc2();
    foreach (object bObj in (object[])bPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        foreach (object fObj in (object[])((IBody2)bObj).GetFaces())
        {
            IFace2 f = (IFace2)fObj;
            ISurface s = (ISurface)f.GetSurface();
            if (s != null && s.IsCylinder())
            {
                double[] cp = s.CylinderParams as double[];
                if (cp != null && Math.Abs(cp[6] * 1000.0 - 120.0) < 0.1)
                {
                    baseCyl = (IFace2)baseComp.GetCorrespondingEntity(f);
                    break;
                }
            }
        }
        if (baseCyl != null) break;
    }

    IPartDoc pPart = (IPartDoc)pinionComp.GetModelDoc2();
    foreach (object bObj in (object[])pPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        foreach (object fObj in (object[])((IBody2)bObj).GetFaces())
        {
            IFace2 f = (IFace2)fObj;
            ISurface s = (ISurface)f.GetSurface();
            if (s != null && s.IsCylinder())
            {
                double[] cp = s.CylinderParams as double[];
                if (cp != null && Math.Abs(cp[6] * 1000.0 - 21.0) < 0.1)
                {
                    pinionCyl = (IFace2)pinionComp.GetCorrespondingEntity(f);
                    break;
                }
            }
        }
        if (pinionCyl != null) break;
    }

    sb.AppendLine(string.Format("Gear faces found: baseCyl={0}, pinionCyl={1}", baseCyl != null, pinionCyl != null));

    if (baseCyl != null && pinionCyl != null)
    {
        // Add Gear Mate: base-1 (120 teeth) <-> Part4.2-1 (21 teeth)
        // Use AddMate5 with swMateGEAR: ratio = 120 : 21
        adoc.ClearSelection2(true);
        ((IEntity)baseCyl).Select4(false, null);
        ((IEntity)pinionCyl).Select4(true, null);
        int mateErr = 0;
        IMate2 gm = (IMate2)assy.AddMate5(
            (int)swMateType_e.swMateGEAR,
            (int)swMateAlign_e.swMateAlignCLOSEST,
            false, // Flip / Reverse
            0, 0, 0,
            120.0, // Entity 1 (base-1) teeth
            21.0,  // Entity 2 (Part4.2-1) teeth
            0, 0, 0,
            false, false, 0, out mateErr
        );
        adoc.ClearSelection2(true);
        adoc.ForceRebuild3(false);
        sb.AppendLine(string.Format("GearMate created={0} (err={1})", gm != null, mateErr));

        // Verify rotation ratio & direction!
        // Measure base-1 angle before & after rotating steppershaft-1 by +17.1429 deg (1 pinion tooth)
        Func<IComponent2, double> getYawDeg = (c) => {
            double[] a = (double[])c.Transform2.ArrayData;
            return Math.Atan2(a[2], a[0]) * 180.0 / Math.PI;
        };
        double bYaw0 = getYawDeg(baseComp);
        double pYaw0 = getYawDeg(pinionComp);
        IMathTransform sXfBefore = stepperShaft.Transform2;
        IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { px, py, pz });
        IMathVector vec = (IMathVector)mu.CreateVector(new double[] { 0.0, 1.0, 0.0 });
        IMathTransform testRot = (IMathTransform)mu.CreateTransformRotateAxis(pt, vec, (360.0 / 21.0) * Math.PI / 180.0);
        stepperShaft.Transform2 = (MathTransform)sXfBefore.Multiply(testRot);
        adoc.ForceRebuild3(false);
        double bYaw1 = getYawDeg(baseComp);
        double pYaw1 = getYawDeg(pinionComp);
        double dBase = bYaw1 - bYaw0;
        if (dBase > 180) dBase -= 360; if (dBase < -180) dBase += 360;
        double dPinion = pYaw1 - pYaw0;
        if (dPinion > 180) dPinion -= 360; if (dPinion < -180) dPinion += 360;
        sb.AppendLine(string.Format("Motion test (+1 pinion tooth): dPinion={0:F2} deg, dBase={1:F2} deg (expected ~ -3.00 deg, opposite sign!)", dPinion, dBase));
        sb.AppendLine(string.Format("Interference after +1 tooth rotation = {0:F4} mm^3", getGearInterf()));
    }

    // Save MainAssem.SLDASM
    bool saveOk = adoc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errs, ref warns);
    sb.AppendLine("Saved MainAssem.SLDASM: " + saveOk + " (errs=" + errs + ", warns=" + warns + ")");

    // Close-up Top view screenshot
    adoc.ShowNamedView2("*Top", (int)swStandardViews_e.swTopView);
    pinionComp.Select4(false, null, false);
    stepperBody.Select4(true, null, false);
    adoc.ViewZoomToSelection();
    adoc.ClearSelection2(true);
    adoc.Extension.SaveAs(Path.Combine(outDir, "mainassem_basegear_mated.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    sw.CloseAllDocuments(true);
    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
