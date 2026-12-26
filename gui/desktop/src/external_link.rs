use std::process::{Command, Stdio};

// web/src/platform/externalLink.test.ts checks this list against the addresses
// in the page's sources.
const ALLOWED_URLS: &[&str] = &[
    "https://checkout.square.site/merchant/ML0R1476JKAT8/checkout/EMRU53TKKUEYTV6NPYSRLAIT?src=webqr",
    "https://github.com/TempoFRC/Tempo/releases/latest",
    "https://docs.tempofrc.com/",
    "https://docs.tempofrc.com/getting-started/installation/#java-annotation-processor",
];

fn browser_command(input: &str, platform: &str) -> Result<Command, String> {
    let parsed = tauri::Url::parse(input).map_err(|_| "Invalid external URL.")?;
    if parsed.scheme() != "https" {
        return Err("External links must use HTTPS.".into());
    }
    // Only an exact allow-list entry, including its path and query, reaches the OS opener.
    let approved = ALLOWED_URLS
        .iter()
        .copied()
        .find(|allowed| *allowed == input)
        .ok_or("External URL is not allowed.")?;
    let mut command = Command::new(match platform {
        "linux" => "xdg-open",
        "macos" => "open",
        "windows" => "cmd.exe",
        _ => return Err("External links are unavailable on this platform.".into()),
    });
    if platform == "windows" {
        command.args(["/d", "/c", "start", ""]);
    }
    command
        .arg(approved)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    #[cfg(target_os = "windows")]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x08000000;
        command.creation_flags(CREATE_NO_WINDOW);
    }
    Ok(command)
}

#[tauri::command]
pub async fn open_external_url(url: String) -> Result<(), String> {
    let mut command = browser_command(&url, std::env::consts::OS)?;
    tauri::async_runtime::spawn_blocking(move || {
        let status = command
            .status()
            .map_err(|error| format!("Could not start the system browser: {error}"))?;
        if status.success() {
            Ok(())
        } else {
            Err("The system browser could not open the link.".into())
        }
    })
    .await
    .map_err(|error| format!("Could not open the system browser: {error}"))?
}

#[cfg(test)]
mod tests {
    use super::{browser_command, open_external_url, ALLOWED_URLS};
    use std::ffi::OsStr;

    fn local_origin() -> tauri::Url {
        if cfg!(windows) {
            "http://tauri.localhost"
        } else {
            "tauri://localhost"
        }
        .parse()
        .unwrap()
    }

    fn opener_ipc_error(label: &str, origin: tauri::Url) -> String {
        let app = tauri::test::mock_builder()
            .invoke_handler(tauri::generate_handler![open_external_url])
            .build(tauri::generate_context!())
            .unwrap();
        let webview = tauri::WebviewWindowBuilder::new(&app, label, Default::default())
            .build()
            .unwrap();
        tauri::test::get_ipc_response(
            &webview,
            tauri::webview::InvokeRequest {
                cmd: "open_external_url".into(),
                callback: tauri::ipc::CallbackFn(0),
                error: tauri::ipc::CallbackFn(1),
                url: origin,
                // An unapproved URL distinguishes command validation from ACL denial without opening a browser.
                body: serde_json::json!({ "url": "https://example.com" }).into(),
                headers: Default::default(),
                invoke_key: tauri::test::INVOKE_KEY.into(),
            },
        )
        .expect_err("IPC must reject the URL or the caller")
        .as_str()
        .unwrap()
        .to_owned()
    }

    #[test]
    fn main_webview_can_reach_the_opener_validation() {
        assert_eq!(
            opener_ipc_error("main", local_origin()),
            "External URL is not allowed."
        );
    }

    #[test]
    fn other_local_windows_cannot_invoke_the_opener() {
        for label in ["secondary", "tutorial", "main-preview"] {
            let error = opener_ipc_error(label, local_origin());
            assert!(
                error.contains("open_external_url") && error.contains("not allowed"),
                "{label}: {error}"
            );
        }
    }

    #[test]
    fn remote_content_in_main_cannot_invoke_the_opener() {
        let error = opener_ipc_error("main", "https://example.com".parse().unwrap());
        assert!(
            error.contains("open_external_url") && error.contains("not allowed"),
            "{error}"
        );
    }

    #[test]
    fn capabilities_limit_the_opener_to_the_main_webview() {
        use tauri::ipc::Origin;

        let mut context: tauri::Context<tauri::test::MockRuntime> = tauri::generate_context!();
        let authority = context.runtime_authority_mut();
        for (window, webview) in [
            ("main", "lesson"),
            ("secondary", "secondary"),
            ("main-preview", "main-preview"),
        ] {
            assert!(
                authority
                    .resolve_access("open_external_url", window, webview, &Origin::Local)
                    .is_none(),
                "{window}/{webview}"
            );
        }
    }

    #[test]
    fn approved_url_uses_each_platforms_browser_launcher() {
        for url in ALLOWED_URLS.iter().copied() {
            for (platform, program, prefix) in [
                ("linux", "xdg-open", vec![]),
                ("macos", "open", vec![]),
                ("windows", "cmd.exe", vec!["/d", "/c", "start", ""]),
            ] {
                let command = browser_command(url, platform).unwrap();
                assert_eq!(command.get_program(), OsStr::new(program));
                let expected: Vec<_> = prefix.into_iter().chain([url]).collect();
                assert_eq!(command.get_args().collect::<Vec<_>>(), expected);
            }
        }
    }

    #[test]
    fn no_approved_url_holds_a_character_the_windows_launcher_reads() {
        for url in ALLOWED_URLS {
            assert!(
                !url.contains(['&', '|', '^', '%', '<', '>', '"', ' ']),
                "{url}"
            );
        }
    }

    #[test]
    fn malformed_and_non_https_urls_are_rejected() {
        for url in [
            "",
            "not a url",
            "//checkout.square.site/",
            "http://checkout.square.site/",
            "file:///tmp/donate.html",
            "javascript:alert(1)",
            "data:text/html,donate",
            "mailto:team@example.com",
        ] {
            assert!(browser_command(url, "linux").is_err(), "{url:?}");
        }
    }

    #[test]
    fn only_the_exact_allow_list_entry_is_authorized() {
        let approved = ALLOWED_URLS[0];
        for url in [
            approved.replace("https:", "http:"),
            approved.replace("checkout.square.site", "checkout.square.site.evil.example"),
            approved.replace("checkout.square.site", "checkout.square.site@evil.example"),
            approved.replace("checkout.square.site", "user@checkout.square.site"),
            approved.replace("checkout.square.site", "checkout.square.site:443"),
            approved.replace("ML0R1476JKAT8", "OTHER_MERCHANT"),
            approved.replace("EMRU53TKKUEYTV6NPYSRLAIT", "OTHER_CHECKOUT"),
            approved.replace("?src=webqr", ""),
            approved.replace("?src=webqr", "?src=other"),
            approved.replace("/merchant/", "/unused/../merchant/"),
            approved.replace("/merchant/", "/%6derchant/"),
            approved.replace("https://", "https:\\\\"),
            format!(" {approved}"),
            format!("{approved} "),
            format!("{approved}#fragment"),
            format!("{approved}&redirect=https://evil.example"),
        ] {
            assert!(browser_command(&url, "linux").is_err(), "{url:?}");
        }
    }

    #[test]
    fn shell_metacharacters_never_reach_a_launcher() {
        for suffix in [
            " & calc.exe",
            "; calc",
            "\ncalc",
            "\r\ncalc",
            "\"",
            "'",
            "`calc`",
            "$(calc)",
            "%COMSPEC%",
            "\0",
        ] {
            let url = format!("{}{suffix}", ALLOWED_URLS[0]);
            for platform in ["linux", "macos", "windows"] {
                assert!(
                    browser_command(&url, platform).is_err(),
                    "{platform}: {url:?}"
                );
            }
        }
    }

    #[test]
    fn unsupported_platforms_are_rejected() {
        assert!(browser_command(ALLOWED_URLS[0], "android").is_err());
    }

    #[test]
    fn native_command_rejects_an_unapproved_url_before_launching() {
        let result =
            tauri::async_runtime::block_on(open_external_url("https://example.com".into()));
        assert_eq!(result.unwrap_err(), "External URL is not allowed.");
    }
}
