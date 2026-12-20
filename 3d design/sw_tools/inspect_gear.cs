string gearPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\claw_gear.SLDPRT";
string outDir = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\sw_tools";

int errors = 0, warnings = 0;
IModelDoc2 gdoc = (IModelDoc2)sw.OpenDoc6(gearPath, (int)swDocumentTypes_e.swDocPART, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
if (gdoc == null) return "Failed to open claw_gear.SLDPRT (errors=" + errors + ", warnings=" + warnings + ")";
sw.ActivateDoc3(gdoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errors);

StringBuilder sb = new StringBuilder();
sb.AppendLine("Opened: " + gdoc.GetTitle());

// Feature tree
sb.AppendLine("--- Features ---");
IFeature feat = (IFeature)gdoc.FirstFeature();
while (feat != null)
{
    sb.AppendLine("  " + feat.Name + " [" + feat.GetTypeName2() + "] suppressed=" + feat.IsSuppressed());
    feat = (IFeature)feat.GetNextFeature();
}

// Bodies
IPartDoc part = (IPartDoc)gdoc;
object solidBodies = part.GetBodies2((int)swBodyType_e.swSolidBody, false);
object sheetBodies = part.GetBodies2((int)swBodyType_e.swSheetBody, false);
object allBodies = part.GetBodies2((int)swBodyType_e.swAllBodies, false);
sb.AppendLine("SolidBodies: " + (solidBodies == null ? 0 : ((object[])solidBodies).Length));
sb.AppendLine("SheetBodies: " + (sheetBodies == null ? 0 : ((object[])sheetBodies).Length));
sb.AppendLine("AllBodies:   " + (allBodies == null ? 0 : ((object[])allBodies).Length));

if (allBodies != null)
{
    foreach (object bObj in (object[])allBodies)
    {
        IBody2 b = (IBody2)bObj;
        double[] box = (double[])b.GetBodyBox();
        sb.AppendLine(string.Format("  Body '{0}' Type={1} IsMesh={2} Faces={3} Box(mm)=[{4:F3},{5:F3},{6:F3}] to [{7:F3},{8:F3},{9:F3}] Size=({10:F3}, {11:F3}, {12:F3})",
            b.Name, b.GetType(), b.IsMeshBody(), b.GetFaceCount(),
            box[0]*1000, box[1]*1000, box[2]*1000,
            box[3]*1000, box[4]*1000, box[5]*1000,
            (box[3]-box[0])*1000, (box[4]-box[1])*1000, (box[5]-box[2])*1000));
    }
}

// Part bounding box
double[] pbox = (double[])part.GetPartBox(true);
if (pbox != null && pbox.Length == 6)
{
    sb.AppendLine(string.Format("PartBox(mm): [{0:F3}, {1:F3}, {2:F3}] to [{3:F3}, {4:F3}, {5:F3}] | Size: X={6:F3}, Y={7:F3}, Z={8:F3}",
        pbox[0]*1000, pbox[1]*1000, pbox[2]*1000,
        pbox[3]*1000, pbox[4]*1000, pbox[5]*1000,
        (pbox[3]-pbox[0])*1000, (pbox[4]-pbox[1])*1000, (pbox[5]-pbox[2])*1000));
}

// Screenshots: Isometric, Top, Front
gdoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
gdoc.ViewZoomtofit2();
gdoc.Extension.SaveAs(Path.Combine(outDir, "gear_iso.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

gdoc.ShowNamedView2("*Top", (int)swStandardViews_e.swTopView);
gdoc.ViewZoomtofit2();
gdoc.Extension.SaveAs(Path.Combine(outDir, "gear_top.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

gdoc.ShowNamedView2("*Front", (int)swStandardViews_e.swFrontView);
gdoc.ViewZoomtofit2();
gdoc.Extension.SaveAs(Path.Combine(outDir, "gear_front.png"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);

// Export STL for exact geometric analysis
bool stlOk = gdoc.Extension.SaveAs(Path.Combine(outDir, "claw_gear_ref.stl"), (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);
sb.AppendLine("STL export ok=" + stlOk + " (errors=" + errors + ", warnings=" + warnings + ")");

return sb.ToString();
