try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4.SLDASM";
    string gearPath  = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\claw_gear_solid.SLDPRT";
    string outDir    = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";

    int errs = 0, warns = 0;
    if (doc == null || doc.GetType() != (int)swDocumentTypes_e.swDocASSEMBLY)
    {
        doc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    }
    sw.ActivateDoc3(doc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);
    IAssemblyDoc assy = (IAssemblyDoc)doc;

    // Open gear silently in background so AddComponent5 succeeds
    IModelDoc2 gearDoc = (IModelDoc2)sw.OpenDoc6(gearPath, (int)swDocumentTypes_e.swDocPART, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    if (gearDoc == null) return "Error: Could not open claw_gear_solid.SLDPRT";
    sw.ActivateDoc3(doc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);

    // Check if claw_gear_solid is already inserted (from previous unsaved attempt)
    IComponent2 gearComp = null;
    foreach (object cObj in (object[])assy.GetComponents(false))
    {
        IComponent2 c = (IComponent2)cObj;
        if (c.Name2.StartsWith("claw_gear_solid")) { gearComp = c; break; }
    }
    if (gearComp == null)
    {
        // Insert component near the servo shaft: (21.32, -60.45, 76.50) mm
        gearComp = (IComponent2)assy.AddComponent5(
            gearPath,
            (int)swAddComponentConfigOptions_e.swAddComponentConfigOptions_CurrentSelectedConfig,
            "", false, "",
            0.02132, -0.06045, 0.07650
        );
    }
    if (gearComp == null) return "Error: AddComponent5 returned null.";

    // Find servo-3
    IComponent2 servo = null;
    IComponent2 claw = null;
    foreach (object cObj in (object[])assy.GetComponents(false))
    {
        IComponent2 c = (IComponent2)cObj;
        if (c.Name2 == "SG90 - Micro Servo 9g - Tower Pro.1-3") servo = c;
        if (c.Name2 == "claw-1") claw = c;
    }
    if (servo == null) return "Error: SG90 - Micro Servo 9g - Tower Pro.1-3 not found.";

    // Helper: find face on a component's part doc, then get corresponding entity in assembly via GetCorrespondingEntity
    // 1) Servo shaft cylinder (r = 2.500 mm, D = 5.000 mm, Area ~ 66.76 mm^2)
    // 2) Servo collar plane (Area ~ 103.89 mm^2, AsmNormal = (0,-1,0))
    IFace2 servoCylFace = null;
    IFace2 servoCollarFace = null;
    IMathTransform sXform = servo.Transform2;
    IMathUtility mu = (IMathUtility)sw.GetMathUtility();
    IPartDoc sPart = (IPartDoc)servo.GetModelDoc2();
    foreach (object bObj in (object[])sPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        IBody2 b = (IBody2)bObj;
        foreach (object fObj in (object[])b.GetFaces())
        {
            IFace2 f = (IFace2)fObj;
            ISurface s = (ISurface)f.GetSurface();
            if (s == null) continue;
            if (s.IsCylinder())
            {
                double[] cp = s.CylinderParams as double[];
                if (cp != null && Math.Abs(cp[6]*1000.0 - 2.500) < 0.02 && f.GetArea()*1e6 > 50.0)
                {
                    servoCylFace = (IFace2)servo.GetCorrespondingEntity(f);
                }
            }
            else if (s.IsPlane())
            {
                double area = f.GetArea() * 1e6;
                if (Math.Abs(area - 103.89) < 2.0)
                {
                    servoCollarFace = (IFace2)servo.GetCorrespondingEntity(f);
                }
            }
        }
    }

    // 3) Gear bore cylinder (r = 2.750 mm)
    // 4) Gear Z=0 planar face (normal (0, 0, -1) in part space, oz = 0)
    IFace2 gearCylFace = null;
    IFace2 gearBaseFace = null;
    IPartDoc gPart = (IPartDoc)gearComp.GetModelDoc2();
    foreach (object bObj in (object[])gPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        IBody2 b = (IBody2)bObj;
        foreach (object fObj in (object[])b.GetFaces())
        {
            IFace2 f = (IFace2)fObj;
            ISurface s = (ISurface)f.GetSurface();
            if (s == null) continue;
            if (s.IsCylinder())
            {
                double[] cp = s.CylinderParams as double[];
                if (cp != null && Math.Abs(cp[6]*1000.0 - 2.750) < 0.02)
                {
                    gearCylFace = (IFace2)gearComp.GetCorrespondingEntity(f);
                }
            }
            else if (s.IsPlane())
            {
                double[] fb = f.GetBox() as double[];
                if (fb != null && Math.Abs(fb[2]) < 1e-4 && Math.Abs(fb[5]) < 1e-4 && f.GetArea() * 1e6 > 50.0)
                {
                    gearBaseFace = (IFace2)gearComp.GetCorrespondingEntity(f);
                }
            }
        }
    }

    if (servoCylFace == null || servoCollarFace == null || gearCylFace == null || gearBaseFace == null)
    {
        return string.Format("Error finding faces: servoCyl={0}, servoCollar={1}, gearCyl={2}, gearBase={3}",
            servoCylFace != null, servoCollarFace != null, gearCylFace != null, gearBaseFace != null);
    }

    // Add Concentric Mate
    doc.ClearSelection2(true);
    ((IEntity)servoCylFace).Select4(false, null);
    ((IEntity)gearCylFace).Select4(true, null);
    int mateErr = 0;
    IMate2 m1 = (IMate2)assy.AddMate5(
        (int)swMateType_e.swMateCONCENTRIC,
        (int)swMateAlign_e.swMateAlignCLOSEST,
        false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out mateErr
    );

    // Add Coincident Mate (Anti-Aligned: servoCollar normal points -Y out of servo, gearBase normal points -Z out of gear -> Anti-Aligned puts gear extending along -Y!)
    doc.ClearSelection2(true);
    ((IEntity)servoCollarFace).Select4(false, null);
    ((IEntity)gearBaseFace).Select4(true, null);
    int mateErr2 = 0;
    IMate2 m2 = (IMate2)assy.AddMate5(
        (int)swMateType_e.swMateCOINCIDENT,
        (int)swMateAlign_e.swMateAlignANTI_ALIGNED,
        false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out mateErr2
    );

    doc.ClearSelection2(true);
    doc.ForceRebuild3(false);

    // Save Assem4 (or Assem4_with_gear.SLDASM if Assem4.SLDASM is locked/read-only)
    string savedTo = assemPath;
    bool saveOk = false;
    if (!doc.IsOpenedReadOnly())
    {
        saveOk = doc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errs, ref warns);
    }
    if (!saveOk)
    {
        savedTo = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4_solid_gear.SLDASM";
        saveOk = doc.Extension.SaveAs(savedTo, (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);
    }

    // Zoom to end-effector and capture bottom & iso screenshots
    servo.Select4(false, null, false);
    gearComp.Select4(true, null, false);
    if (claw != null) claw.Select4(true, null, false);
    doc.ViewZoomToSelection();
    doc.ClearSelection2(true);
    doc.Extension.SaveAs(Path.Combine(outDir, "assem4_gear_iso.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    doc.ShowNamedView2("*Bottom", (int)swStandardViews_e.swBottomView);
    servo.Select4(false, null, false);
    gearComp.Select4(true, null, false);
    if (claw != null) claw.Select4(true, null, false);
    doc.ViewZoomToSelection();
    doc.ClearSelection2(true);
    doc.Extension.SaveAs(Path.Combine(outDir, "assem4_gear_bottom.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    double[] gBox = gearComp.GetBox(false, false) as double[];
    string gBoxStr = gBox != null ? string.Format("[{0:F2},{1:F2},{2:F2}]..[{3:F2},{4:F2},{5:F2}]mm", gBox[0]*1000, gBox[1]*1000, gBox[2]*1000, gBox[3]*1000, gBox[4]*1000, gBox[5]*1000) : "n/a";

    return string.Format("Inserted {0}\nConcentricMate={1} (err={2})\nCoincidentMate={3} (err={4})\nGearBox={5}\nSaved={6} to {7} (errs={8}, warns={9})",
        gearComp.Name2, m1 != null, mateErr, m2 != null, mateErr2, gBoxStr, saveOk, savedTo, errs, warns);
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
