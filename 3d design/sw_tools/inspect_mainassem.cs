try {
    string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\MainAssem.SLDASM";
    string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";
    int errs = 0, warns = 0;
    IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
    if (adoc == null) return "Failed to open MainAssem.SLDASM (errs=" + errs + ", warns=" + warns + ")";
    sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);

    IAssemblyDoc assy = (IAssemblyDoc)adoc;
    StringBuilder sb = new StringBuilder();
    sb.AppendLine("Opened: " + adoc.GetTitle() + " | ReadOnly=" + adoc.IsOpenedReadOnly());

    // List all components (including inside subassemblies!)
    object[] comps = assy.GetComponents(false) as object[];
    sb.AppendLine("--- Components (" + (comps == null ? 0 : comps.Length) + ") ---");
    if (comps != null)
    {
        foreach (object cObj in comps)
        {
            IComponent2 c = (IComponent2)cObj;
            double[] box = c.GetBox(false, false) as double[];
            string bStr = (box != null && box.Length == 6)
                ? string.Format("[{0:F1},{1:F1},{2:F1}]..[{3:F1},{4:F1},{5:F1}]", box[0]*1000, box[1]*1000, box[2]*1000, box[3]*1000, box[4]*1000, box[5]*1000)
                : "n/a";
            sb.AppendLine(string.Format("  {0} | Suppressed={1} Fixed={2} | Box={3} | Path={4}",
                c.Name2, c.IsSuppressed(), c.IsFixed(), bStr, c.GetPathName()));
        }
    }

    // List all top-level mates
    sb.AppendLine("\n--- Top-Level Mates ---");
    IFeature feat = (IFeature)adoc.FirstFeature();
    while (feat != null)
    {
        if (feat.GetTypeName2() == "MateGroup")
        {
            IFeature sub = (IFeature)feat.GetFirstSubFeature();
            while (sub != null)
            {
                IMate2 mate = sub.GetSpecificFeature2() as IMate2;
                var entList = new List<string>();
                if (mate != null)
                {
                    for (int i = 0; i < mate.GetMateEntityCount(); i++)
                    {
                        IMateEntity2 me = (IMateEntity2)mate.MateEntity(i);
                        IComponent2 mc = (IComponent2)me.ReferenceComponent;
                        entList.Add(mc != null ? mc.Name2 : "?");
                    }
                }
                sb.AppendLine(string.Format("  {0} [{1}] suppressed={2}: {3}",
                    sub.Name, sub.GetTypeName2(), sub.IsSuppressed(), string.Join(" <-> ", entList)));
                sub = (IFeature)sub.GetNextSubFeature();
            }
        }
        feat = (IFeature)feat.GetNextFeature();
    }

    // Save Isometric and Top screenshots
    adoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
    adoc.ViewZoomtofit2();
    adoc.Extension.SaveAs(Path.Combine(outDir, "mainassem_iso.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    adoc.ShowNamedView2("*Top", (int)swStandardViews_e.swTopView);
    adoc.ViewZoomtofit2();
    adoc.Extension.SaveAs(Path.Combine(outDir, "mainassem_top.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);

    return sb.ToString();
} catch (Exception ex) {
    return "EXCEPTION: " + ex.ToString();
}
