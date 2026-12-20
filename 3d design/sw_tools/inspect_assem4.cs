string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4.SLDASM";
string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";

int errors = 0, warnings = 0;
IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
if (adoc == null) return "Failed to open Assem4.SLDASM (errors=" + errors + ", warnings=" + warnings + ")";
sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errors);

StringBuilder sb = new StringBuilder();
sb.AppendLine("Opened: " + adoc.GetTitle());

IAssemblyDoc assy = (IAssemblyDoc)adoc;
object compsObj = assy.GetComponents(false); // all components
if (compsObj != null)
{
    object[] comps = (object[])compsObj;
    sb.AppendLine("--- Components (" + comps.Length + ") ---");
    foreach (object cObj in comps)
    {
        IComponent2 c = (IComponent2)cObj;
        double[] box = c.GetBox(false, false) as double[];
        IMathTransform xform = c.Transform2;
        double[] xd = xform != null ? (xform.ArrayData as double[]) : null;
        string pos = xd != null ? string.Format("({0:F2},{1:F2},{2:F2})mm", xd[9]*1000, xd[10]*1000, xd[11]*1000) : "n/a";
        string bStr = (box != null && box.Length == 6)
            ? string.Format("[{0:F1},{1:F1},{2:F1}]..[{3:F1},{4:F1},{5:F1}]", box[0]*1000, box[1]*1000, box[2]*1000, box[3]*1000, box[4]*1000, box[5]*1000)
            : "n/a";
        sb.AppendLine(string.Format("  {0} | Suppressed={1} Fixed={2} | Origin={3} | Box={4} | Path={5}",
            c.Name2, c.IsSuppressed(), c.IsFixed(), pos, bStr, c.GetPathName()));
    }
}

sb.AppendLine("--- Mates ---");
IFeature feat = (IFeature)adoc.FirstFeature();
while (feat != null)
{
    string t = feat.GetTypeName2();
    if (t == "MateGroup")
    {
        IFeature sub = (IFeature)feat.GetFirstSubFeature();
        while (sub != null)
        {
            sb.AppendLine("  Mate: " + sub.Name + " [" + sub.GetTypeName2() + "] suppressed=" + sub.IsSuppressed());
            sub = (IFeature)sub.GetNextSubFeature();
        }
    }
    feat = (IFeature)feat.GetNextFeature();
}

adoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
adoc.ViewZoomtofit2();
adoc.Extension.SaveAs(Path.Combine(outDir, "assem4_before.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

return sb.ToString();
