//! src/cli_plate_pictures.cpp: which plates of an exported project get pictures, and the thumbnails of the G-code.

use std::path::Path;

use libslic3r::format::bbs_3mf::{PlateData, StoreParams};
use libslic3r::gcode::thumbnail_data::{ThumbnailsList, Vec2ds};
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;

use crate::cli_gl_context::{gl_context, gl_context_description};
use crate::cli_slice_export::resources_dir;
use crate::plate_pictures::{Drawer, PlatePictures, PlateRequest, Renderer};

/// `ExportPictures`: what was drawn for an exported project.
#[derive(Debug, Default)]
pub(crate) struct ExportPictures {
    /// The numbers of the plates whose main picture was drawn.
    pub(crate) drawn: Vec<i32>,
    /// Why nothing could be drawn; empty where nothing had to be, too.
    pub(crate) not_drawn: String,
    pub(crate) renderer: String,
    pub(crate) seconds: f64,
}

fn file_there(path: &str) -> bool {
    !path.is_empty() && Path::new(path).exists()
}

/// `make_drawer`: a drawer for `model` and what draws; the error is the sentence.
fn make_drawer(model: &Model, config: &DynamicPrintConfig, plate_origins: &[(f64, f64)]) -> Result<(Drawer, String), String> {
    let renderer = Renderer::current();
    let context = gl_context(renderer)?;
    let description = gl_context_description(context.info());
    match Drawer::init(context, renderer, model, config, plate_origins, &resources_dir().join("shaders")) {
        Ok(drawer) => Ok((drawer, description)),
        Err(why) => Err(format!("OpenGL started ({description}) but {why}. Pass --no-plate-pictures to skip the pictures without this note.")),
    }
}

/// The plates of an export, as [`draw_export_pictures`] asks for them.
pub(crate) struct ExportedPlates<'a> {
    pub(crate) origins: &'a [(f64, f64)],
    /// The plates this run sliced.
    pub(crate) sliced: &'a [bool],
    /// The printable instances on each.
    pub(crate) object_counts: &'a [usize],
    /// `--skip-useless-pick`
    pub(crate) skip_useless_pick: bool,
}

/// `draw_export_pictures`: draws what the sliced plates of `store` lack and gives it to the writer. The export has taken away
/// every picture that no longer shows its plate, so what is left is kept.
pub(crate) fn draw_export_pictures(store: &mut StoreParams, of: &ExportedPlates<'_>) -> ExportPictures {
    let mut out = ExportPictures::default();
    // What each plate lacks (BambuStudio.cpp 8099-8189; OrcaSlicer.cpp 7433-7523; Snapmaker_Orca.cpp 5370-5452).
    let request = |(i, plate): (usize, &PlateData)| {
        let mut request = PlateRequest {
            plate_index: i,
            main: !plate.plate_thumbnail.is_valid() && !file_there(&plate.thumbnail_file),
            no_light: !file_there(&plate.no_light_thumbnail_file),
            top_pick: !file_there(&plate.top_file) || !file_there(&plate.pick_file),
        };
        // BambuStudio.cpp 8446, OrcaSlicer.cpp 7831, Snapmaker_Orca.cpp 5738.
        let objects = of.object_counts.get(i).copied().unwrap_or(0);
        if of.skip_useless_pick && (objects <= 1 || objects > 64) {
            request.top_pick = false;
        }
        (of.sliced.get(i) == Some(&true) && (request.main || request.no_light || request.top_pick)).then_some(request)
    };
    let requests: Vec<PlateRequest> = store.plate_data_list.iter().enumerate().filter_map(request).collect();
    let (Some(model), Some(config), false) = (&store.model, &store.config, requests.is_empty()) else { return out };

    let started = std::time::Instant::now();
    let mut drawer = match make_drawer(model, config, of.origins) {
        Ok((drawer, renderer)) => {
            out.renderer = renderer;
            drawer
        }
        Err(why) => {
            out.not_drawn = why;
            return out;
        }
    };
    let mut drawn: Vec<PlatePictures> = store.plate_data_list.iter().map(|_| PlatePictures::default()).collect();
    for request in &requests {
        let mut pictures = drawer.draw_plate(request);
        let plate = &mut store.plate_data_list[request.plate_index];
        // As the official records a drawn picture for the writer (BambuStudio.cpp 8345, 8394, 8468-8469).
        if pictures.main.is_valid() {
            plate.plate_thumbnail = std::mem::take(&mut pictures.main);
            plate.thumbnail_file.clear();
            out.drawn.push(request.plate_index as i32 + 1);
        }
        if pictures.no_light.is_valid() {
            plate.no_light_thumbnail_file = "valid_no_light".to_owned();
        }
        if pictures.top.is_valid() && pictures.pick.is_valid() {
            plate.top_file = "valid_top".to_owned();
            plate.pick_file = "valid_pick".to_owned();
        }
        drawn[request.plate_index] = pictures;
    }
    out.seconds = started.elapsed().as_secs_f64();

    // The writer's lists, one entry per plate: an empty picture is not written, and a plate's kept file is written from its
    // name.
    for (plate, pictures) in store.plate_data_list.iter().zip(drawn) {
        store.thumbnail_data.push(plate.plate_thumbnail.clone());
        store.no_light_thumbnail_data.push(pictures.no_light);
        store.top_thumbnail_data.push(pictures.top);
        store.pick_thumbnail_data.push(pictures.pick);
    }
    out
}

/// The drawer of the G-code thumbnails: one for the whole run, as the official keeps one (`opengl_valid`, BambuStudio.cpp
/// 7743-7744).
#[derive(Default)]
pub(crate) struct GcodeThumbnails {
    drawer: Option<Result<Drawer, String>>,
}

impl GcodeThumbnails {
    /// `gcode_thumbnail_callback` and the call of its callback for a plate. The error is why there is none, on the first call
    /// only.
    pub(crate) fn draw(
        &mut self, model: &Model, config: &DynamicPrintConfig, plate_origins: &[(f64, f64)], sizes: &Vec2ds, plate_index: usize,
    ) -> Result<ThumbnailsList, String> {
        let first = self.drawer.is_none();
        match self.drawer.get_or_insert_with(|| make_drawer(model, config, plate_origins).map(|(drawer, _)| drawer)) {
            Ok(drawer) => {
                drawer.set_plates(config, plate_origins);
                Ok(drawer.gcode_thumbnails(sizes, plate_index))
            }
            Err(why) if first => Err(why.clone()),
            Err(_) => Ok(ThumbnailsList::new()),
        }
    }
}
