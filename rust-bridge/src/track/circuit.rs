/// The live driver accepts only circuits with measured profiles and checked loaders.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum Circuit {
    Misano,
    Nurburgring,
}
impl Circuit {
    pub(crate) fn name(self) -> &'static str {
        match self {
            Self::Misano => "misano",
            Self::Nurburgring => "nurburgring",
        }
    }
}
