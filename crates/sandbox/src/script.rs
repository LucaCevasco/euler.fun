use std::path::Path;

use crate::app::UiCommand;

/// Commands keyed by the frame they run in, read from a RON list of
/// `(frame, command)` pairs.
#[derive(Debug, Clone, Default)]
pub struct Script(Vec<(u64, UiCommand)>);

impl Script {
    pub fn parse(text: &str) -> Result<Self, ron::error::SpannedError> {
        let mut steps: Vec<(u64, UiCommand)> = ron::from_str(text)?;
        steps.sort_by_key(|&(frame, _)| frame);
        Ok(Self(steps))
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// The commands of `frame`, in file order.
    pub fn due(&self, frame: u64) -> impl Iterator<Item = UiCommand> + '_ {
        let start = self.0.partition_point(|&(f, _)| f < frame);
        self.0[start..]
            .iter()
            .take_while(move |&&(f, _)| f == frame)
            .map(|(_, command)| command.clone())
    }

    pub fn last_frame(&self) -> u64 {
        self.0.last().map_or(0, |&(frame, _)| frame)
    }
}
