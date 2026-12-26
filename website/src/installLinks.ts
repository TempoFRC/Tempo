// Addresses the release publishes: the Installation page renders them. An entry whose url is empty renders as pending text, so
// filling one in is a one-line change here.

export interface ReleaseLink { label: string; url: string }

export const pendingText = '(URL published at release)';

export const gui: ReleaseLink = { label: 'gui.tempofrc.com', url: 'https://gui.tempofrc.com' };

// The maven host's root is the Maven repository, and each descriptor is
// served beside it, the jsonUrl `gradlew vendordep -PpublicRelease` writes.
// The 2027 descriptors are named after the rows of wpilib2027Bundles.
const mavenHost = 'https://maven.tempofrc.com';
const descriptor = (file: string): ReleaseLink => ({ label: file, url: `${mavenHost}/${file}` });
export const vendordep = {
  y2026: descriptor('Tempo.json'),
  alpha6: descriptor('Tempo-wpilib2027-alpha6.json'),
  alpha7: descriptor('Tempo-wpilib2027-alpha7.json'),
  alpha8: descriptor('Tempo-wpilib2027-alpha8.json'),
  beta1: descriptor('Tempo-wpilib2027-beta1.json'),
};

// Release files are assets of the GitHub releases in the TempoFRC/Tempo
// repository. An asset whose name carries no version is served from the
// newest release at releases/latest/download/<name>.
const releases = 'https://github.com/TempoFRC/Tempo/releases';
const latest = `${releases}/latest`;
const download = (name: string) => `${latest}/download/${name}`;

// Offline vendordep bundles, release assets built by `gradlew offlineBundle`:
// one zip per descriptor, holding the descriptor under vendordeps/ and its
// artifacts under maven/, laid out like a WPILib install so it unzips over one.
const offline = (name: string): ReleaseLink => ({ label: name, url: download(name) });
export const offlineBundle = {
  y2026: offline('Tempo-offline-2026.zip'),
  alpha6: offline('Tempo-offline-wpilib2027-alpha6.zip'),
  alpha7: offline('Tempo-offline-wpilib2027-alpha7.zip'),
  alpha8: offline('Tempo-offline-wpilib2027-alpha8.zip'),
  beta1: offline('Tempo-offline-wpilib2027-beta1.zip'),
};

// Desktop bundles carry fixed names in every release, so
// each link always serves the newest build; macOS is one universal build.
const asset = (label: string, name: string): ReleaseLink => ({ label, url: download(name) });
export const desktop = {
  releases: { label: 'the latest release on GitHub', url: latest },
  windowsInstaller: asset('Installer (.exe)', 'Tempo-GUI-windows-setup.exe'),
  windowsPortable: asset('Portable (.exe)', 'Tempo-GUI-windows-portable.exe'),
  macos: asset('Disk image (.dmg), Apple Silicon and Intel', 'Tempo-GUI-macos.dmg'),
  linuxAppImage: asset('AppImage', 'Tempo-GUI-linux.AppImage'),
  linuxDeb: asset('Debian package (.deb)', 'Tempo-GUI-linux.deb'),
};
