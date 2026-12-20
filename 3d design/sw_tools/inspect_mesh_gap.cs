try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4_solid_gear.SLDASM";
    int errs = 0, warns = 0;
    IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    if (adoc == null) return "Failed to open Assem4_solid_gear.SLDASM";
    sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);

    IAssemblyDoc assy = (IAssemblyDoc)adoc;
    StringBuilder sb = new StringBuilder();

    // 1. Inspect Mates and their mated entities/components
    sb.AppendLine("--- Mates involving Servo-3, claw-1, claw_adapter-1, Part3-1, claw_gear_solid-1 ---");
    IFeature feat = (IFeature)adoc.FirstFeature();
    while (feat != null)
    {
        if (feat.GetTypeName2() == "MateGroup")
        {
            IFeature sub = (IFeature)feat.GetFirstSubFeature();
            while (sub != null)
            {
                IMate2 mate = sub.GetSpecificFeature2() as IMate2;
                if (mate != null)
                {
                    int nEnt = mate.GetMateEntityCount();
                    var entList = new List<string>();
                    for (int i = 0; i < nEnt; i++)
                    {
                        IMateEntity2 me = (IMateEntity2)mate.MateEntity(i);
                        IComponent2 mc = (IComponent2)me.ReferenceComponent;
                        entList.Add(mc != null ? mc.Name2 : "?");
                    }
                    string joined = string.Join(" <-> ", entList);
                    if (joined.Contains("Tower Pro.1-3") || joined.Contains("claw") || joined.Contains("Part3"))
                    {
                        sb.AppendLine(string.Format("  {0} [{1}] ({2}): {3}", sub.Name, sub.GetTypeName2(), mate.Type, joined));
                    }
                }
                sub = (IFeature)sub.GetNextSubFeature();
            }
        }
        feat = (IFeature)feat.GetNextFeature();
    }

    // 2. Inspect Part3.SLDPRT and claw_adapter.SLDPRT features & dimensions
    string[] partsToInspect = { "Part3-1", "claw_adapter-1", "claw-1", "SG90 - Micro Servo 9g - Tower Pro.1-3", "claw_gear_solid-1" };
    foreach (string cname in partsToInspect)
    {
        IComponent2 comp = null;
        foreach (object cObj in (object[])assy.GetComponents(false))
        {
            IComponent2 c = (IComponent2)cObj;
            if (c.Name2 == cname) { comp = c; break; }
        }
        if (comp == null) continue;
        IModelDoc2 cdoc = (IModelDoc2)comp.GetModelDoc2();
        double[] box = comp.GetBox(false, false) as double[];
        sb.AppendLine(string.Format("\n--- {0} ({1}) Box(mm)=[{2:F2},{3:F2},{4:F2}]..[{5:F2},{6:F2},{7:F2}] ---",
            cname, cdoc != null ? cdoc.GetTitle() : "null",
            box[0]*1000, box[1]*1000, box[2]*1000, box[3]*1000, box[4]*1000, box[5]*1000));

        if (cdoc != null && (cname == "Part3-1" || cname == "claw_adapter-1"))
        {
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
                            sb.AppendLine(string.Format("    Dim {0} = {1:F3}", d.FullName, d.GetType() == (int)swDimensionType_e.swAngularDimension ? val*180/Math.PI : val*1000));
                        }
                        dd = (IDisplayDimension)f.GetNextDisplayDimension(dd);
                    }
                }
                f = (IFeature)f.GetNextFeature();
            }
        }
    }

    // 3. Check interference between claw_gear_solid-1 and claw-1!
    IInterferenceDetectionMgr idm = (IInterferenceDetectionMgr)assy.InterferenceDetectionManager;
    idm.TreatCoincidenceAsInterference = false;
    idm.CreateFastenersFolder = false;
    object[] interfs = idm.GetInterferences() as object[];
    sb.AppendLine("\n--- Interferences (" + (interfs == null ? 0 : interfs.Length) + ") ---");
    if (interfs != null)
    {
        foreach (object iObj in interfs)
        {
            IInterference inf = (IInterference)iObj;
            object[] icomps = inf.Components as object[];
            if (icomps != null)
            {
                var names = new List<string>();
                foreach (object cObj in icomps) names.Add(((IComponent2)cObj).Name2);
                string j = string.Join(" & ", names);
                if (j.Contains("claw") || j.Contains("Tower Pro.1-3"))
                {
                    sb.AppendLine(string.Format("  Interference: {0} | Vol={1:F3} mm^3", j, inf.Volume * 1e9));
                }
            }
        }
    }
    idm.Done();

    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
