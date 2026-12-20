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

    // Update D1@Sketch16 in Part3.SLDPRT from 10.0 mm to 13.0 mm (3.0 mm backwards)
    IModelDoc2 p3doc = (IModelDoc2)part3.GetModelDoc2();
    IDimension dimSlot = (IDimension)p3doc.Parameter("D1@Sketch16");
    if (dimSlot == null) return "Error: D1@Sketch16 not found.";
    double oldVal = dimSlot.GetSystemValue2("") * 1000.0;
    dimSlot.SetSystemValue3(0.0130, (int)swSetValueInConfiguration_e.swSetValue_InThisConfiguration, null);
    p3doc.ForceRebuild3(false);
    p3doc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errs, ref warns);

    // Check Sketch17 circle centers after rebuild to verify screw holes moved with the slot
    StringBuilder sb = new StringBuilder();
    sb.AppendLine(string.Format("Updated D1@Sketch16: {0:F3} mm -> {1:F3} mm", oldVal, dimSlot.GetSystemValue2("") * 1000.0));
    IFeature sf17 = (IFeature)((IPartDoc)p3doc).FeatureByName("Sketch17");
    ISketch sk17 = (ISketch)sf17.GetSpecificFeature2();
    foreach (object sgObj in (object[])sk17.GetSketchSegments())
    {
        ISketchSegment sg = (ISketchSegment)sgObj;
        if (sg.GetType() == (int)swSketchSegments_e.swSketchARC)
        {
            ISketchArc arc = (ISketchArc)sg;
            ISketchPoint cp = (ISketchPoint)arc.GetCenterPoint2();
            sb.AppendLine(string.Format("  Sketch17 Hole center=({0:F2}, {1:F2}) mm", cp.X*1000, cp.Y*1000));
        }
    }

    // Rebuild assembly
    adoc.ForceRebuild3(false);

    // Check interference between claw-1 and claw_gear_solid-1
    IInterferenceDetectionMgr idm = (IInterferenceDetectionMgr)assy.InterferenceDetectionManager;
    idm.TreatCoincidenceAsInterference = false;
    idm.CreateFastenersFolder = false;
    object[] interfs = idm.GetInterferences() as object[];
    int clawGearInf = 0;
    if (interfs != null)
    {
        foreach (object iObj in interfs)
        {
            IInterference inf = (IInterference)iObj;
            object[] icomps = inf.Components as object[];
            if (icomps == null) continue;
            var names = new List<string>();
            foreach (object cObj in icomps) names.Add(((IComponent2)cObj).Name2);
            string j = string.Join(" & ", names);
            if (j.Contains("claw-1") && j.Contains("claw_gear_solid-1"))
            {
                clawGearInf++;
                sb.AppendLine(string.Format("  Remaining Interference: {0} | Vol={1:F3} mm^3", j, inf.Volume * 1e9));
            }
        }
    }
    idm.Done();
    sb.AppendLine("Claw-Gear Interferences: " + clawGearInf);

    // Zoom Bottom view of end-effector
    adoc.ShowNamedView2("*Bottom", (int)swStandardViews_e.swBottomView);
    servo.Select4(false, null, false);
    gear.Select4(true, null, false);
    claw.Select4(true, null, false);
    adoc.ViewZoomToSelection();
    adoc.ClearSelection2(true);
    adoc.Extension.SaveAs(Path.Combine(outDir, "assem4_mesh_check.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
