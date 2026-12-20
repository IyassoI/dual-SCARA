<#
.SYNOPSIS
    Zero-cost, direct COM bridge to control SolidWorks on Windows using official SolidWorks Interop DLLs.
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 status
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 inspect
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 dims
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 set-dim -Name "D1@Sketch1" -Value 25.0
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 mass
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 screenshot -Path "preview.png"
    powershell -ExecutionPolicy Bypass -File sw_tools\sw_ctl.ps1 run -CodeFile "my_task.cs"
#>
[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [ValidateSet("status", "inspect", "dims", "set-dim", "mass", "open", "new", "save", "rebuild", "screenshot", "run")]
    [string]$Action = "status",

    [string]$Path = "",
    [string]$DocType = "part",
    [string]$Name = "",
    [double]$Value = 0,
    [string]$Units = "mm",
    [string]$Code = "",
    [string]$CodeFile = "",
    [switch]$Launch,
    [switch]$ZoomFit
)

$ErrorActionPreference = "Stop"

# Locate SolidWorks Interop DLLs
$swRedistPaths = @(
    "C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist",
    "C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS (2)\api\redist"
)
$redistDir = $swRedistPaths | Where-Object { Test-Path (Join-Path $_ "SolidWorks.Interop.sldworks.dll") } | Select-Object -First 1
if (-not $redistDir) {
    throw "Could not find SolidWorks.Interop.sldworks.dll in standard SolidWorks installation folders."
}

$sldworksDll = Join-Path $redistDir "SolidWorks.Interop.sldworks.dll"
$swconstDll  = Join-Path $redistDir "SolidWorks.Interop.swconst.dll"
$cosworksDll = Join-Path $redistDir "SolidWorks.Interop.cosworks.dll"

$refs = @($sldworksDll, $swconstDll)
if (Test-Path $cosworksDll) { $refs += $cosworksDll }

# Preload SolidWorks Interop assemblies into the current AppDomain so runtime binding succeeds
foreach ($dll in $refs) {
    [void][System.Reflection.Assembly]::LoadFrom($dll)
}

$bridgeSource = @"
using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class SwBridge
{
    public static ISldWorks App;
    public static bool SpawnedNew = false;

    public static void Connect(bool launchIfClosed)
    {
        try
        {
            object obj = Marshal.GetActiveObject("SldWorks.Application");
            App = (ISldWorks)obj;
            SpawnedNew = false;
            return;
        }
        catch (COMException)
        {
            bool isRunning = System.Diagnostics.Process.GetProcessesByName("SLDWORKS").Length > 0;
            if (!isRunning && !launchIfClosed)
            {
                throw new Exception("SolidWorks is not running. Start SolidWorks or pass -Launch.");
            }
            Type swType = Type.GetTypeFromProgID("SldWorks.Application");
            if (swType == null) throw new Exception("SldWorks.Application ProgID not registered.");
            App = (ISldWorks)Activator.CreateInstance(swType);
            App.Visible = true;
            SpawnedNew = true;
        }
    }

    public static void DisconnectIfSpawned()
    {
        if (SpawnedNew && App != null)
        {
            try { App.CloseAllDocuments(true); } catch {}
            try { App.ExitApp(); } catch {}
        }
    }

    public static string DocTypeName(int t)
    {
        if (t == (int)swDocumentTypes_e.swDocPART) return "Part";
        if (t == (int)swDocumentTypes_e.swDocASSEMBLY) return "Assembly";
        if (t == (int)swDocumentTypes_e.swDocDRAWING) return "Drawing";
        return "Unknown(" + t + ")";
    }

    public static string GetStatus()
    {
        ISldWorks sw = App;
        StringBuilder sb = new StringBuilder();
        sb.AppendLine("SolidWorks Revision: " + sw.RevisionNumber());
        IModelDoc2 active = (IModelDoc2)sw.ActiveDoc;
        if (active != null)
        {
            sb.AppendLine("Active Document: " + active.GetTitle());
            sb.AppendLine("Active Type: " + DocTypeName(active.GetType()));
            sb.AppendLine("Active Path: " + active.GetPathName());
        }
        else
        {
            sb.AppendLine("Active Document: (none)");
        }

        object docsObj = sw.GetDocuments();
        if (docsObj != null)
        {
            object[] docs = (object[])docsObj;
            sb.AppendLine("Open Documents (" + docs.Length + "):");
            foreach (object dObj in docs)
            {
                IModelDoc2 d = (IModelDoc2)dObj;
                if (d != null)
                {
                    sb.AppendLine("  - [" + DocTypeName(d.GetType()) + "] " + d.GetTitle() + " | " + d.GetPathName());
                }
            }
        }
        return sb.ToString();
    }

    public static string Inspect()
    {
        ISldWorks sw = App;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        if (doc == null) return "No active document.";
        StringBuilder sb = new StringBuilder();
        sb.AppendLine("Document: " + doc.GetTitle() + " (" + DocTypeName(doc.GetType()) + ")");
        sb.AppendLine("Path: " + doc.GetPathName());

        IConfiguration cfg = (IConfiguration)doc.GetActiveConfiguration();
        if (cfg != null) sb.AppendLine("Active Config: " + cfg.Name);

        sb.AppendLine("--- Feature Tree ---");
        IFeature feat = (IFeature)doc.FirstFeature();
        int count = 0;
        while (feat != null && count < 300)
        {
            string fType = feat.GetTypeName2();
            bool suppressed = feat.IsSuppressed();
            sb.AppendLine("  " + feat.Name + " [" + fType + "]" + (suppressed ? " (SUPPRESSED)" : ""));
            feat = (IFeature)feat.GetNextFeature();
            count++;
        }

        if (doc.GetType() == (int)swDocumentTypes_e.swDocASSEMBLY)
        {
            IAssemblyDoc assy = (IAssemblyDoc)doc;
            object compsObj = assy.GetComponents(true);
            if (compsObj != null)
            {
                object[] comps = (object[])compsObj;
                sb.AppendLine("--- Top-Level Components (" + comps.Length + ") ---");
                foreach (object cObj in comps)
                {
                    IComponent2 c = (IComponent2)cObj;
                    if (c != null)
                    {
                        string state = c.IsSuppressed() ? "Suppressed" : (c.IsFixed() ? "Fixed" : "Float");
                        sb.AppendLine("  - " + c.Name2 + " [" + state + "] -> " + c.GetPathName());
                    }
                }
            }
        }
        return sb.ToString();
    }

    public static string GetDimensions()
    {
        ISldWorks sw = App;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        if (doc == null) return "No active document.";
        StringBuilder sb = new StringBuilder();
        sb.AppendLine("Dimensions in " + doc.GetTitle() + ":");
        IFeature feat = (IFeature)doc.FirstFeature();
        while (feat != null)
        {
            IDisplayDimension dispDim = (IDisplayDimension)feat.GetFirstDisplayDimension();
            while (dispDim != null)
            {
                IDimension dim = (IDimension)dispDim.GetDimension2(0);
                if (dim != null)
                {
                    double val = dim.GetSystemValue2("");
                    int dimType = dim.GetType();
                    // Linear dims are in meters in SW system units, angular in radians
                    string formatted = (dimType == (int)swDimensionType_e.swAngularDimension)
                        ? string.Format("{0:F3} deg", val * 180.0 / Math.PI)
                        : string.Format("{0:F3} mm", val * 1000.0);
                    sb.AppendLine("  " + dim.FullName + " = " + formatted + "  (Feature: " + feat.Name + ")");
                }
                dispDim = (IDisplayDimension)feat.GetNextDisplayDimension(dispDim);
            }
            feat = (IFeature)feat.GetNextFeature();
        }
        return sb.ToString();
    }

    public static string SetDimension(string dimName, double value, string units)
    {
        ISldWorks sw = App;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        if (doc == null) throw new Exception("No active document.");
        IDimension dim = (IDimension)doc.Parameter(dimName);
        if (dim == null) throw new Exception("Dimension not found: " + dimName);

        double sysVal = value;
        string u = (units ?? "mm").ToLowerInvariant();
        if (u == "mm") sysVal = value / 1000.0;
        else if (u == "cm") sysVal = value / 100.0;
        else if (u == "m") sysVal = value;
        else if (u == "in") sysVal = value * 0.0254;
        else if (u == "deg") sysVal = value * Math.PI / 180.0;
        else if (u == "rad") sysVal = value;

        int res = dim.SetSystemValue3(sysVal, (int)swSetValueInConfiguration_e.swSetValue_InThisConfiguration, null);
        doc.ForceRebuild3(false);
        return string.Format("Updated {0} to {1} {2} (result={3}) and rebuilt.", dimName, value, units, res);
    }

    public static string GetMassProperties()
    {
        ISldWorks sw = App;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        if (doc == null) return "No active document.";
        int status = 0;
        double[] mp = (double[])doc.Extension.GetMassProperties(1, ref status);
        if (mp == null || mp.Length < 12) return "Could not compute mass properties (status=" + status + ").";

        StringBuilder sb = new StringBuilder();
        sb.AppendLine("Mass Properties for " + doc.GetTitle() + ":");
        sb.AppendLine(string.Format("  Center of Mass (mm): X={0:F3}, Y={1:F3}, Z={2:F3}", mp[0]*1000, mp[1]*1000, mp[2]*1000));
        sb.AppendLine(string.Format("  Volume (cm^3):       {0:F4}", mp[3]*1e6));
        sb.AppendLine(string.Format("  Surface Area (cm^2): {0:F4}", mp[4]*1e4));
        sb.AppendLine(string.Format("  Mass (g):            {0:F4} ({1:F6} kg)", mp[5]*1000, mp[5]));
        sb.AppendLine(string.Format("  Moments Ixx,Iyy,Izz (kg*m^2): {0:E4}, {1:E4}, {2:E4}", mp[6], mp[7], mp[8]));
        return sb.ToString();
    }

    public static string OpenDocument(string path)
    {
        ISldWorks sw = App;
        string full = Path.GetFullPath(path);
        if (!File.Exists(full)) throw new FileNotFoundException("File not found: " + full);
        string ext = Path.GetExtension(full).ToLowerInvariant();
        int docType = (int)swDocumentTypes_e.swDocPART;
        if (ext == ".sldasm") docType = (int)swDocumentTypes_e.swDocASSEMBLY;
        else if (ext == ".slddrw") docType = (int)swDocumentTypes_e.swDocDRAWING;

        int errors = 0;
        int warnings = 0;
        IModelDoc2 doc = (IModelDoc2)sw.OpenDoc6(full, docType, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
        if (doc == null) throw new Exception("Failed to open " + full + " (errors=" + errors + ", warnings=" + warnings + ")");
        return "Opened: " + doc.GetTitle() + " (warnings=" + warnings + ")";
    }

    public static string NewDocument(string docTypeStr)
    {
        ISldWorks sw = App;
        string t = (docTypeStr ?? "part").ToLowerInvariant();
        int pref = (int)swUserPreferenceStringValue_e.swDefaultTemplatePart;
        if (t == "assembly" || t == "asm") pref = (int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly;
        else if (t == "drawing" || t == "drw") pref = (int)swUserPreferenceStringValue_e.swDefaultTemplateDrawing;

        string template = sw.GetUserPreferenceStringValue(pref);
        if (string.IsNullOrEmpty(template)) throw new Exception("Default template not configured in SolidWorks for: " + t);
        IModelDoc2 doc = (IModelDoc2)sw.NewDocument(template, 0, 0, 0);
        if (doc == null) throw new Exception("Failed to create new " + t + " from template " + template);
        return "Created new " + t + ": " + doc.GetTitle();
    }

    public static string SaveDocument(string path)
    {
        ISldWorks sw = App;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        if (doc == null) throw new Exception("No active document.");
        int errors = 0;
        int warnings = 0;
        bool ok;
        if (string.IsNullOrEmpty(path))
        {
            ok = doc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref errors, ref warnings);
            return "Saved active doc: ok=" + ok + " (errors=" + errors + ", warnings=" + warnings + ")";
        }
        else
        {
            string full = Path.GetFullPath(path);
            ok = doc.Extension.SaveAs(full, (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);
            return "Saved As " + full + ": ok=" + ok + " (errors=" + errors + ", warnings=" + warnings + ")";
        }
    }

    public static string Rebuild()
    {
        IModelDoc2 doc = (IModelDoc2)App.ActiveDoc;
        if (doc == null) throw new Exception("No active document.");
        bool ok = doc.ForceRebuild3(false);
        return "Rebuilt " + doc.GetTitle() + ": " + ok;
    }

    public static string Screenshot(string path, bool zoomFit)
    {
        ISldWorks sw = App;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        if (doc == null) throw new Exception("No active document.");
        if (zoomFit) doc.ViewZoomtofit2();
        string full = Path.GetFullPath(string.IsNullOrEmpty(path) ? "sw_screenshot.png" : path);
        int errors = 0;
        int warnings = 0;
        bool ok = doc.Extension.SaveAs(full, (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);
        return "Screenshot saved to " + full + ": ok=" + ok + " (errors=" + errors + ", warnings=" + warnings + ")";
    }
}
"@

if (-not ("SwBridge" -as [type])) {
    Add-Type -TypeDefinition $bridgeSource -ReferencedAssemblies $refs -Language CSharp
}

[SwBridge]::Connect($Launch.IsPresent)

try {
    switch ($Action) {
        "status"     { [SwBridge]::GetStatus() }
        "inspect"    { [SwBridge]::Inspect() }
        "dims"       { [SwBridge]::GetDimensions() }
        "set-dim"    { [SwBridge]::SetDimension($Name, $Value, $Units) }
        "mass"       { [SwBridge]::GetMassProperties() }
        "open"       { [SwBridge]::OpenDocument($Path) }
        "new"        { [SwBridge]::NewDocument($DocType) }
        "save"       { [SwBridge]::SaveDocument($Path) }
        "rebuild"    { [SwBridge]::Rebuild() }
        "screenshot" { [SwBridge]::Screenshot($Path, $ZoomFit.IsPresent) }
        "run"        {
            $userCode = if ($CodeFile) { Get-Content -Raw -Path $CodeFile } else { $Code }
            if (-not $userCode) { throw "Provide -Code or -CodeFile for action 'run'." }
            $className = "SwTask_" + [Guid]::NewGuid().ToString("N")
            $tail = if ($userCode -match '\breturn\b') { "" } else { 'return "Done";' }
            $taskSrc = @"
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;
public static class $className
{
    public static object Execute(object swObj)
    {
        ISldWorks sw = (ISldWorks)swObj;
        IModelDoc2 doc = (IModelDoc2)sw.ActiveDoc;
        $userCode
        $tail
    }
}
"@
            Add-Type -TypeDefinition $taskSrc -ReferencedAssemblies $refs -Language CSharp -IgnoreWarnings
            $res = Invoke-Expression "[$className]::Execute([SwBridge]::App)"
            if ($null -ne $res) { $res }
        }
    }
} finally {
    [SwBridge]::DisconnectIfSpawned()
}
