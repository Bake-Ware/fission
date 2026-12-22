//! Writing pictures: PNG, a folder of PNGs, or a GIF or film through ffmpeg.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

/// What an output path asks for, by its ending.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Png,
    Gif,
    Film,
    /// A PNG per frame.
    Folder,
}

impl Kind {
    pub fn of(path: &Path) -> Result<Kind, String> {
        let text = path.to_string_lossy();
        let ending = path.extension().map(|e| e.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        Ok(match ending.as_str() {
            _ if text.ends_with('/') || path.is_dir() => Kind::Folder,
            "" => Kind::Folder,
            "png" => Kind::Png,
            "gif" => Kind::Gif,
            "mp4" | "webm" => Kind::Film,
            other => return Err(format!("'{text}': can't write .{other} (png, gif, mp4, webm, or a folder)")),
        })
    }
}

/// A file written, and its size in bytes.
#[derive(Clone, Debug, serde::Serialize)]
pub struct Written {
    pub path: PathBuf,
    pub bytes: u64,
    pub size: [u32; 2],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub frames: Option<usize>,
}

impl Written {
    fn of(path: &Path, size: [u32; 2], frames: Option<usize>) -> Result<Written, String> {
        let error = |e| format!("{}: {e}", path.display());
        let bytes = if path.is_dir() {
            (0..frames.unwrap_or(0)).filter_map(|i| std::fs::metadata(frame_path(path, i)).ok()).map(|m| m.len()).sum()
        } else {
            std::fs::metadata(path).map_err(error)?.len()
        };
        Ok(Written { path: path.to_path_buf(), bytes, size, frames })
    }

    /// `out/a.png (1280x800, 214 KB)`
    pub fn describe(&self) -> String {
        let frames = self.frames.map_or(String::new(), |n| format!("{n} frames, "));
        format!("{} ({frames}{}x{}, {})", self.path.display(), self.size[0], self.size[1], file_size(self.bytes))
    }
}

pub fn file_size(bytes: u64) -> String {
    match bytes {
        0..=999 => format!("{bytes} bytes"),
        1000..=999_999 => format!("{} KB", bytes / 1000),
        _ => format!("{:.1} MB", bytes as f64 / 1e6),
    }
}

fn make_folder(folder: &Path) -> Result<(), String> {
    if folder.as_os_str().is_empty() {
        return Ok(());
    }
    std::fs::create_dir_all(folder).map_err(|e| format!("{}: {e}", folder.display()))
}

pub fn write_png(path: &Path, size: [u32; 2], rgba: &[u8]) -> Result<Written, String> {
    make_folder(path.parent().unwrap_or(Path::new("")))?;
    let error = |e: &dyn std::fmt::Display| format!("{}: {e}", path.display());
    let file = std::fs::File::create(path).map_err(|e| error(&e))?;
    let encoder = image::codecs::png::PngEncoder::new_with_quality(
        std::io::BufWriter::new(file),
        image::codecs::png::CompressionType::Default,
        image::codecs::png::FilterType::Adaptive,
    );
    // Every pixel is opaque: three channels do.
    let rgb: Vec<u8> = rgba.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]).collect();
    image::ImageEncoder::write_image(encoder, &rgb, size[0], size[1], image::ExtendedColorType::Rgb8).map_err(|e| error(&e))?;
    Written::of(path, size, None)
}

fn frame_path(folder: &Path, i: usize) -> PathBuf {
    folder.join(format!("f{i:04}.png"))
}

/// Takes an animation's frames one by one.
pub struct Film {
    path: PathBuf,
    size: [u32; 2],
    frames: usize,
    ffmpeg: Option<Child>,
}

impl Film {
    pub fn start(path: &Path, size: [u32; 2], fps: u32) -> Result<Film, String> {
        let kind = Kind::of(path)?;
        let ffmpeg = match kind {
            Kind::Png => return Err(format!("'{}': an animation is a gif, mp4 or webm, or a folder of frames", path.display())),
            Kind::Folder => {
                make_folder(path)?;
                None
            }
            Kind::Gif | Kind::Film => {
                make_folder(path.parent().unwrap_or(Path::new("")))?;
                let mut cmd = Command::new("ffmpeg");
                cmd.args(["-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba"]);
                cmd.args(["-s", &format!("{}x{}", size[0], size[1]), "-r", &fps.to_string(), "-i", "-"]);
                if kind == Kind::Gif {
                    // One palette for the whole film and an ordered dither:
                    // still areas stay the same from frame to frame, and GIF
                    // stores only what changes.
                    cmd.args(["-vf", "split[a][b];[a]palettegen=stats_mode=full[p];[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle", "-loop", "0"]);
                } else {
                    cmd.args(["-pix_fmt", "yuv420p", "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2"]);
                    if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("mp4")) {
                        cmd.args(["-movflags", "faststart"]);
                    }
                }
                let child = cmd.arg(path).stdin(Stdio::piped()).stdout(Stdio::null()).spawn();
                Some(child.map_err(|e| format!("can't run ffmpeg (install it, or give a folder for PNG frames): {e}"))?)
            }
        };
        Ok(Film { path: path.to_path_buf(), size, frames: 0, ffmpeg })
    }

    pub fn add(&mut self, rgba: &[u8]) -> Result<(), String> {
        match &mut self.ffmpeg {
            Some(child) => child.stdin.as_mut().unwrap().write_all(rgba).map_err(|e| format!("ffmpeg stopped: {e}"))?,
            None => {
                write_png(&frame_path(&self.path, self.frames), self.size, rgba)?;
            }
        }
        self.frames += 1;
        Ok(())
    }

    pub fn finish(mut self) -> Result<Written, String> {
        if let Some(mut child) = self.ffmpeg.take() {
            drop(child.stdin.take());
            let status = child.wait().map_err(|e| format!("ffmpeg: {e}"))?;
            if !status.success() {
                return Err(format!("ffmpeg couldn't write {}", self.path.display()));
            }
        } else {
            // Frames left from a longer run before would play on after these.
            for i in self.frames.. {
                if std::fs::remove_file(frame_path(&self.path, i)).is_err() {
                    break;
                }
            }
        }
        Written::of(&self.path, self.size, Some(self.frames))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ending_says_what_to_write() {
        let kind = |p: &str| Kind::of(Path::new(p));
        assert_eq!(kind("a/b.PNG"), Ok(Kind::Png));
        assert_eq!(kind("b.gif"), Ok(Kind::Gif));
        assert_eq!(kind("b.mp4"), Ok(Kind::Film));
        assert_eq!(kind("out/frames"), Ok(Kind::Folder));
        assert_eq!(kind("out/v1.2/"), Ok(Kind::Folder));
        assert!(kind("b.jpg").unwrap_err().contains(".jpg"));
    }

    #[test]
    fn sizes_read_well() {
        assert_eq!(file_size(999), "999 bytes");
        assert_eq!(file_size(214_900), "214 KB");
        assert_eq!(file_size(2_340_000), "2.3 MB");
    }

    #[test]
    fn a_folder_of_frames_drops_stale_ones() {
        let folder = std::env::temp_dir().join(format!("fission-frames-{}", std::process::id()));
        let run = |n: usize| {
            let mut film = Film::start(&folder, [2, 1], 10).unwrap();
            (0..n).for_each(|_| film.add(&[1, 2, 3, 255, 4, 5, 6, 255]).unwrap());
            film.finish().unwrap()
        };
        assert_eq!(run(3).frames, Some(3));
        let second = run(2);
        assert_eq!(std::fs::read_dir(&folder).unwrap().count(), 2);
        assert!(second.bytes > 0);
        let read = image::open(folder.join("f0000.png")).unwrap().to_rgb8();
        assert_eq!(read.into_raw(), vec![1, 2, 3, 4, 5, 6]);
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
