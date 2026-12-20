int errs = 0, warns = 0;
string assemPath = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4.SLDASM";
string outPath   = @"G:\Main\ECU\Y5 SEM1\Design of Mechatronics\Project\new arm\Assem4_with_gear.SLDASM";
IModelDoc2 adoc = (IModelDoc2)sw.OpenDoc6(assemPath, (int)swDocumentTypes_e.swDocASSEMBLY, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errs, ref warns);
sw.ActivateDoc3(adoc.GetTitle(), false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errs);

bool ro = adoc.IsOpenedReadOnly();
bool dirty = adoc.GetSaveFlag();
bool saveOk = false;
string savedTo = assemPath;
if (!ro)
{
    saveOk = adoc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errs, ref warns);
}
if (!saveOk)
{
    savedTo = outPath;
    saveOk = adoc.Extension.SaveAs(outPath, (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errs, ref warns);
}
return string.Format("ReadOnly={0} Dirty={1} SaveOk={2} SavedTo={3} errs={4} warns={5}", ro, dirty, saveOk, savedTo, errs, warns);
