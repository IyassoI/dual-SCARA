try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4_solid_gear.SLDASM";
    int errs = 0, warns = 0;
    IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);
    IAssemblyDoc assy = (IAssemblyDoc)adoc;

    StringBuilder sb = new StringBuilder();

    // 1. Inspect Part3 Sketch16 & Sketch17 dimensions & coordinates
    IComponent2 part3 = null, claw = null, gear = null, servo = null;
    foreach (object cObj in (object[])assy.GetComponents(false))
    {
        IComponent2 c = (IComponent2)cObj;
        if (c.Name2 == "Part3-1") part3 = c;
        if (c.Name2 == "claw-1") claw = c;
        if (c.Name2 == "claw_gear_solid-1") gear = c;
        if (c.Name2 == "SG90 - Micro Servo 9g - Tower Pro.1-3") servo = c;
    }

    IModelDoc2 p3doc = (IModelDoc2)part3.GetModelDoc2();
    string[] skNames = { "Sketch15", "Sketch16", "Sketch17" };
    foreach (string sn in skNames)
    {
        IFeature sf = (IFeature)((IPartDoc)p3doc).FeatureByName(sn);
        if (sf == null) continue;
        sb.AppendLine("--- " + sn + " ---");
        IDisplayDimension dd = (IDisplayDimension)sf.GetFirstDisplayDimension();
        while (dd != null)
        {
            IDimension d = (IDimension)dd.GetDimension2(0);
            if (d != null)
            {
                sb.AppendLine(string.Format("  {0} = {1:F3} mm", d.FullName, d.GetSystemValue2("") * 1000.0));
            }
            dd = (IDisplayDimension)sf.GetNextDisplayDimension(dd);
        }
        ISketch sk = (ISketch)sf.GetSpecificFeature2();
        object[] segs = sk.GetSketchSegments() as object[];
        if (segs != null)
        {
            sb.AppendLine("  Segments: " + segs.Length);
            foreach (object sgObj in segs)
            {
                ISketchSegment sg = (ISketchSegment)sgObj;
                if (sg.GetType() == (int)swSketchSegments_e.swSketchLINE)
                {
                    ISketchLine ln = (ISketchLine)sg;
                    ISketchPoint p1 = (ISketchPoint)ln.GetStartPoint2();
                    ISketchPoint p2 = (ISketchPoint)ln.GetEndPoint2();
                    sb.AppendLine(string.Format("    Line ({0:F2},{1:F2}) -> ({2:F2},{3:F2})", p1.X*1000, p1.Y*1000, p2.X*1000, p2.Y*1000));
                }
                else if (sg.GetType() == (int)swSketchSegments_e.swSketchARC)
                {
                    ISketchArc arc = (ISketchArc)sg;
                    ISketchPoint cp = (ISketchPoint)arc.GetCenterPoint2();
                    sb.AppendLine(string.Format("    Circle/Arc center=({0:F2},{1:F2}) r={2:F2}", cp.X*1000, cp.Y*1000, arc.GetRadius()*1000));
                }
            }
        }
    }

    // 2. Measure claw-1 rack teeth position in assembly coordinates!
    // Export claw-1 & gear bounding / vertex points in assembly coordinates around Y=-70..-57
    IMathTransform clawXform = claw.Transform2;
    IMathUtility mu = (IMathUtility)sw.GetMathUtility();
    IPartDoc clawPart = (IPartDoc)claw.GetModelDoc2();
    double[] clawBox = claw.GetBox(false, false) as double[];
    sb.AppendLine(string.Format("\nclaw-1 Box: X=[{0:F2},{1:F2}], Y=[{2:F2},{3:F2}], Z=[{4:F2},{5:F2}]",
        clawBox[0]*1000, clawBox[3]*1000, clawBox[1]*1000, clawBox[4]*1000, clawBox[2]*1000, clawBox[5]*1000));

    // Find claw-1 vertices near the gear (X in [10..35], Y in [-72..-58], Z in [65..90])
    double minZ = 999, maxZ = -999;
    var rackPts = new List<double[]>();
    foreach (object bObj in (object[])clawPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        IBody2 b = (IBody2)bObj;
        foreach (object vObj in (object[])b.GetVertices())
        {
            IVertex v = (IVertex)vObj;
            double[] p = (double[])v.GetPoint();
            IMathPoint mp = (IMathPoint)mu.CreatePoint(p);
            mp = (IMathPoint)mp.MultiplyTransform(clawXform);
            double[] ap = (double[])mp.ArrayData;
            double x = ap[0]*1000, y = ap[1]*1000, z = ap[2]*1000;
            if (x > 12 && x < 30 && y > -72 && y < -59 && z > 68 && z < 90)
            {
                rackPts.Add(new double[] { x, y, z });
                if (z < minZ) minZ = z;
                if (z > maxZ) maxZ = z;
            }
        }
    }
    sb.AppendLine(string.Format("Claw rack vertices near gear (count={0}): Z range=[{1:F3}..{2:F3}]", rackPts.Count, minZ, maxZ));
    // Also find the flat/rack direction vector along claw-1's sliding direction (from LimitDistance1/2 or claw faces)
    foreach (object bObj in (object[])clawPart.GetBodies2((int)swBodyType_e.swSolidBody, false))
    {
        IBody2 b = (IBody2)bObj;
        foreach (object fObj in (object[])b.GetFaces())
        {
            IFace2 f = (IFace2)fObj;
            ISurface s = (ISurface)f.GetSurface();
            if (s != null && s.IsPlane() && f.GetArea()*1e6 > 100.0)
            {
                double[] pp = s.PlaneParams as double[];
                if (pp == null) continue;
                IMathVector mv = (IMathVector)mu.CreateVector(new double[] { pp[0], pp[1], pp[2] });
                mv = (IMathVector)mv.MultiplyTransform(clawXform);
                double[] nv = (double[])mv.ArrayData;
                IMathPoint mp = (IMathPoint)mu.CreatePoint(new double[] { pp[3], pp[4], pp[5] });
                mp = (IMathPoint)mp.MultiplyTransform(clawXform);
                double[] np = (double[])mp.ArrayData;
                sb.AppendLine(string.Format("  Claw Plane Area={0:F1}mm^2 Normal=({1:F3},{2:F3},{3:F3}) Pt=({4:F2},{5:F2},{6:F2})",
                    f.GetArea()*1e6, nv[0], nv[1], nv[2], np[0]*1000, np[1]*1000, np[2]*1000));
            }
        }
    }

    // Gear center in assembly
    double[] gBox = gear.GetBox(false, false) as double[];
    sb.AppendLine(string.Format("\nGear center ~ ({0:F3}, {1:F3}, {2:F3}) | Gear Z=[{3:F3}..{4:F3}]",
        (gBox[0]+gBox[3])*500, (gBox[1]+gBox[4])*500, (gBox[2]+gBox[5])*500, gBox[2]*1000, gBox[5]*1000));

    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
