try {
    string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";
    if (doc == null || doc.GetType() != (int)swDocumentTypes_e.swDocASSEMBLY)
    {
        int errs = 0, warns = 0;
        doc = (IModelDoc2)sw.OpenDoc6(@"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4.SLDASM", (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
        sw.ActivateDoc3(doc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);
    }
    IAssemblyDoc assy = (IAssemblyDoc)doc;

    IComponent2 servo = null;
    IComponent2 claw = null;
    object[] comps = (object[])assy.GetComponents(false);
    foreach (object cObj in comps)
    {
        IComponent2 c = (IComponent2)cObj;
        if (c.Name2 == "SG90 - Micro Servo 9g - Tower Pro.1-3") servo = c;
        if (c.Name2 == "claw-1") claw = c;
    }
    if (servo == null) return "Error: SG90 - Micro Servo 9g - Tower Pro.1-3 not found.";

    StringBuilder sb = new StringBuilder();
    IMathTransform compXform = servo.Transform2;
    IMathUtility mu = (IMathUtility)sw.GetMathUtility();

    IModelDoc2 sDoc = (IModelDoc2)servo.GetModelDoc2();
    sb.AppendLine("servo.GetModelDoc2() = " + (sDoc == null ? "NULL" : sDoc.GetTitle()));
    if (sDoc != null)
    {
        IPartDoc servoPart = (IPartDoc)sDoc;
        object bodiesObj = servoPart.GetBodies2((int)swBodyType_e.swSolidBody, false);
        if (bodiesObj != null)
        {
            foreach (object bObj in (object[])bodiesObj)
            {
                IBody2 b = (IBody2)bObj;
                object facesObj = b.GetFaces();
                if (facesObj == null) continue;
                foreach (object fObj in (object[])facesObj)
                {
                    IFace2 f = (IFace2)fObj;
                    ISurface s = (ISurface)f.GetSurface();
                    if (s == null) continue;
                    if (s.IsCylinder())
                    {
                        double[] cp = s.CylinderParams as double[];
                        if (cp == null) continue;
                        double rMm = cp[6] * 1000.0;
                        if (rMm >= 2.0 && rMm <= 7.0)
                        {
                            IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { cp[0], cp[1], cp[2] });
                            IMathVector vec = (IMathVector)mu.CreateVector(new double[] { cp[3], cp[4], cp[5] });
                            pt = (IMathPoint)pt.MultiplyTransform(compXform);
                            vec = (IMathVector)vec.MultiplyTransform(compXform);
                            double[] pArr = (double[])pt.ArrayData;
                            double[] vArr = (double[])vec.ArrayData;
                            sb.AppendLine(string.Format("CylFace: r={0:F3}mm (D={1:F3}mm) | AsmOrigin=({2:F2},{3:F2},{4:F2}) | AsmAxis=({5:F3},{6:F3},{7:F3}) | Area={8:F2}mm^2",
                                rMm, rMm*2, pArr[0]*1000, pArr[1]*1000, pArr[2]*1000, vArr[0], vArr[1], vArr[2], f.GetArea()*1e6));
                        }
                    }
                    else if (s.IsPlane())
                    {
                        double[] pp = s.PlaneParams as double[];
                        if (pp == null) continue;
                        double areaMm2 = f.GetArea() * 1e6;
                        if (areaMm2 > 10.0 && areaMm2 < 200.0)
                        {
                            IMathPoint pt = (IMathPoint)mu.CreatePoint(new double[] { pp[3], pp[4], pp[5] });
                            IMathVector vec = (IMathVector)mu.CreateVector(new double[] { pp[0], pp[1], pp[2] });
                            pt = (IMathPoint)pt.MultiplyTransform(compXform);
                            vec = (IMathVector)vec.MultiplyTransform(compXform);
                            double[] pArr = (double[])pt.ArrayData;
                            double[] vArr = (double[])vec.ArrayData;
                            sb.AppendLine(string.Format("PlaneFace: Area={0:F2}mm^2 | AsmPt=({1:F2},{2:F2},{3:F2}) | AsmNormal=({4:F3},{5:F3},{6:F3})",
                                areaMm2, pArr[0]*1000, pArr[1]*1000, pArr[2]*1000, vArr[0], vArr[1], vArr[2]));
                        }
                    }
                }
            }
        }
    }

    doc.ClearSelection2(true);
    servo.Select4(false, null, false);
    if (claw != null) claw.Select4(true, null, false);
    doc.ViewZoomToSelection();
    doc.ClearSelection2(true);
    int errors = 0, warnings = 0;
    doc.Extension.SaveAs(Path.Combine(outDir, "assem4_endeffector.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);
    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
