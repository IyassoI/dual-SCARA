try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\MainAssem.SLDASM";
    string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";
    int errs = 0, warns = 0;
    IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);
    IAssemblyDoc assy = (IAssemblyDoc)adoc;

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
    IMathUtility mu = (IMathUtility)sw.GetMathUtility();

    // Helper to inspect part features, dims, and cylindrical faces
    Action<IComponent2> inspectGear = (comp) => {
        sb.AppendLine("\n=== " + comp.Name2 + " ===");
        IModelDoc2 cdoc = (IModelDoc2)comp.GetModelDoc2();
        IFeature f = (IFeature)cdoc.FirstFeature();
        while (f != null)
        {
            string ft = f.GetTypeName2();
            if (ft != "CommentsFolder" && ft != "FavoriteFolder" && ft != "HistoryFolder" &&
                ft != "SelectionSetFolder" && ft != "SensorFolder" && ft != "DocsFolder" &&
                ft != "DetailCabinet" && ft != "SurfaceBodyFolder" && ft != "SolidBodyFolder" &&
                ft != "EnvFolder" && ft != "InkMarkupFolder" && ft != "EqnFolder" &&
                ft != "MaterialFolder" && ft != "RefPlane" && ft != "OriginProfileFeature")
            {
                sb.AppendLine("  Feat: " + f.Name + " [" + ft + "]");
                IDisplayDimension dd = (IDisplayDimension)f.GetFirstDisplayDimension();
                while (dd != null)
                {
                    IDimension d = (IDimension)dd.GetDimension2(0);
                    if (d != null)
                    {
                        double val = d.GetSystemValue2("");
                        int dt = d.GetType();
                        string vStr = (dt == (int)swDimensionType_e.swAngularDimension)
                            ? string.Format("{0:F2} deg", val*180/Math.PI)
                            : string.Format("{0:F3} (mm:{1:F3})", val, val*1000);
                        sb.AppendLine("    Dim " + d.FullName + " = " + vStr);
                    }
                    dd = (IDisplayDimension)f.GetNextDisplayDimension(dd);
                }
            }
            f = (IFeature)f.GetNextFeature();
        }

        // Largest cylindrical faces in assembly coords
        IMathTransform xf = comp.Transform2;
        IPartDoc pd = (IPartDoc)cdoc;
        var cyls = new List<string>();
        foreach (object bObj in (object[])pd.GetBodies2((int)swBodyType_e.swSolidBody, false))
        {
            IBody2 b = (IBody2)bObj;
            foreach (object fObj in (object[])b.GetFaces())
            {
                IFace2 face = (IFace2)fObj;
                ISurface s = (ISurface)face.GetSurface();
                if (s != null && s.IsCylinder())
                {
                    double[] cp = s.CylinderParams as double[];
                    if (cp == null) continue;
                    double rMm = cp[6] * 1000.0;
                    if (rMm > 2.0)
                    {
                        IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { cp[0], cp[1], cp[2] });
                        IMathVector vec = (IMathVector)mu.CreateVector(new double[] { cp[3], cp[4], cp[5] });
                        pt = (IMathPoint)pt.MultiplyTransform(xf);
                        vec = (IMathVector)vec.MultiplyTransform(xf);
                        double[] p = (double[])pt.ArrayData;
                        double[] v = (double[])vec.ArrayData;
                        if (Math.Abs(v[1]) > 0.99) // Y-axis cylinders
                        {
                            string key = string.Format("  Cyl r={0:F3}mm (D={1:F3}mm) CenterXZ=({2:F3},{3:F3}) Area={4:F1}mm^2",
                                rMm, rMm*2, p[0]*1000, p[2]*1000, face.GetArea()*1e6);
                            if (cyls.Count < 8 && !cyls.Contains(key)) cyls.Add(key);
                        }
                    }
                }
            }
        }
        foreach (string cStr in cyls) sb.AppendLine(cStr);
    };

    inspectGear(baseComp);
    inspectGear(pinionComp);

    // Check center-to-center distance and interference between base-1 and Part4.2-1
    double[] bBox = baseComp.GetBox(false, false) as double[];
    double[] pBox = pinionComp.GetBox(false, false) as double[];
    double bx = (bBox[0]+bBox[3])*500, bz = (bBox[2]+bBox[5])*500;
    double px = (pBox[0]+pBox[3])*500, pz = (pBox[2]+pBox[5])*500;
    double dist = Math.Sqrt((px-bx)*(px-bx) + (pz-bz)*(pz-bz));
    sb.AppendLine(string.Format("\nBase centerXZ=({0:F3},{1:F3}), Y=[{2:F2}..{3:F2}]", bx, bz, bBox[1]*1000, bBox[4]*1000));
    sb.AppendLine(string.Format("Pinion centerXZ=({0:F3},{1:F3}), Y=[{2:F2}..{3:F2}]", px, pz, pBox[1]*1000, pBox[4]*1000));
    sb.AppendLine(string.Format("Center-to-Center XZ distance = {0:F3} mm", dist));

    IInterferenceDetectionMgr idm = (IInterferenceDetectionMgr)assy.InterferenceDetectionManager;
    idm.TreatCoincidenceAsInterference = false;
    idm.CreateFastenersFolder = false;
    object[] interfs = idm.GetInterferences() as object[];
    int count = 0;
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
            if (j.Contains("Part4.2-1") || (j.Contains("base-1") && j.Contains("Stepper")))
            {
                count++;
                sb.AppendLine(string.Format("  Interference: {0} | Vol={1:F3} mm^3", j, inf.Volume * 1e9));
            }
        }
    }
    idm.Done();
    sb.AppendLine("Pinion/Base Interferences: " + count);

    // Zoom to base-1 and Part4.2-1 from Top view
    adoc.ShowNamedView2("*Top", (int)swStandardViews_e.swTopView);
    pinionComp.Select4(false, null, false);
    stepperBody.Select4(true, null, false);
    adoc.ViewZoomToSelection();
    adoc.ClearSelection2(true);
    adoc.Extension.SaveAs(Path.Combine(outDir, "mainassem_basegear_top.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
