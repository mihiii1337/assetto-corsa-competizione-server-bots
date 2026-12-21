//! The name identifies a layout. A name alone does not supply a profile.
macro_rules! circuits {
    ($($(#[$attr:meta])* $item:ident => ($id:literal, $label:literal)),+ $(,)?) => {
        #[derive(Default, Clone, Copy, Debug, PartialEq, Eq, Ord, PartialOrd, Hash, serde::Serialize, serde::Deserialize)]
        pub enum Circuit {
            $($(#[$attr])* #[serde(rename = $id)] $item,)+
        }

        impl Circuit {
            pub const ALL: [Self; 25] = [$(Self::$item,)+];

            pub fn from_id(id: &str) -> Option<Self> {
                match id {
                    $($id => Some(Self::$item),)+
                    _ => None,
                }
            }
            pub fn id(self) -> &'static str {
                match self { $(Self::$item => $id,)+ }
            }
            pub fn label(self) -> &'static str {
                match self { $(Self::$item => $label,)+ }
            }
        }
    }
}

circuits! {
    Barcelona => ("barcelona", "Barcelona"),
    BrandsHatch => ("brands_hatch", "Brands Hatch"),
    Cota => ("cota", "Circuit of the Americas"),
    Donington => ("donington", "Donington"),
    Hungaroring => ("hungaroring", "Hungaroring"),
    Imola => ("imola", "Imola"),
    Indianapolis => ("indianapolis", "Indianapolis"),
    Kyalami => ("kyalami", "Kyalami"),
    LagunaSeca => ("laguna_seca", "Laguna Seca"),
    #[default] Misano => ("misano", "Misano"),
    Monza => ("monza", "Monza"),
    MountPanorama => ("mount_panorama", "Mount Panorama"),
    Nurburgring => ("nurburgring", "Nürburgring GP"),
    Nurburgring24h => ("nurburgring_24h", "Nürburgring 24h"),
    OultonPark => ("oulton_park", "Oulton Park"),
    PaulRicard => ("paul_ricard", "Paul Ricard"),
    RedBullRing => ("red_bull_ring", "Red Bull Ring"),
    Silverstone => ("silverstone", "Silverstone"),
    Snetterton => ("snetterton", "Snetterton"),
    Spa => ("spa", "Spa-Francorchamps"),
    Suzuka => ("suzuka", "Suzuka"),
    Valencia => ("valencia", "Valencia"),
    WatkinsGlen => ("watkins_glen", "Watkins Glen"),
    Zandvoort => ("zandvoort", "Zandvoort"),
    Zolder => ("zolder", "Zolder"),
}

impl Circuit {
    pub fn name(self) -> &'static str {
        self.id()
    }
    pub fn cache(self) -> String {
        format!("{}.private.json.gz", self.id())
    }
}
