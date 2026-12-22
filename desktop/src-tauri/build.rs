// Release builds embed a manifest with requireAdministrator: MSFS SimConnect only connects
// when this process is elevated, and the Python backend inherits the elevation.
// Debug builds (cargo run / cargo check) stay unelevated. Opt out: set MFS_NO_ADMIN_MANIFEST=1.
const ADMIN_MANIFEST: &str = r#"<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<assembly xmlns="urn:schemas-microsoft-com:asm.v1" manifestVersion="1.0">
  <dependency>
    <dependentAssembly>
      <assemblyIdentity type="win32" name="Microsoft.Windows.Common-Controls" version="6.0.0.0"
        processorArchitecture="*" publicKeyToken="6595b64144ccf1df" language="*"/>
    </dependentAssembly>
  </dependency>
  <trustInfo xmlns="urn:schemas-microsoft-com:asm.v3">
    <security><requestedPrivileges>
      <requestedExecutionLevel level="requireAdministrator" uiAccess="false"/>
    </requestedPrivileges></security>
  </trustInfo>
  <compatibility xmlns="urn:schemas-microsoft-com:compatibility.v1">
    <application><supportedOS Id="{8e0f7a12-bfb3-4fe8-b9a5-48fd50a15a9a}"/></application>
  </compatibility>
</assembly>
"#;

fn main() {
    println!("cargo:rerun-if-env-changed=MFS_NO_ADMIN_MANIFEST");
    let release = std::env::var("PROFILE").as_deref() == Ok("release");
    let optout = std::env::var("MFS_NO_ADMIN_MANIFEST").is_ok();
    let mut attrs = tauri_build::Attributes::new();
    if release && !optout {
        attrs = attrs.windows_attributes(tauri_build::WindowsAttributes::new().app_manifest(ADMIN_MANIFEST));
    }
    tauri_build::try_build(attrs).expect("tauri build failed");
}
