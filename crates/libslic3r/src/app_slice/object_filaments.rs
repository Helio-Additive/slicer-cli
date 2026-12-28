//! The filaments of the objects of model files: `--load-filament-ids` and what `--replace-filament` made of them.

use crate::model::{Model, ModelConfig};

/// `--load-filament-ids`: one filament for each model file, 0 for none of its own.
#[derive(Clone, Copy, Debug, Default)]
pub struct LoadFilamentIds<'a> {
    pub ids: &'a [i32],
    /// The filaments of the run: the files of `--load-filaments` and the presets of `--filament-preset`.
    pub loaded: usize,
}

impl LoadFilamentIds<'_> {
    /// src/cli_model_load.cpp:457-468: the filament of a file, which has to be one the run has.
    pub(super) fn of_file(&self, index: usize) -> Result<Option<i32>, String> {
        let Some(id) = self.ids.get(index).copied().filter(|id| *id > 0) else { return Ok(None) };
        if id as usize > self.loaded {
            return Err(format!(
                "--load-filament-ids: filament {id} for file {} is past the {} filament(s) loaded; give --load-filaments with at least {id} file(s)",
                index + 1,
                self.loaded
            ));
        }
        Ok(Some(id))
    }
}

/// The settings each object has of its own, for the other models a run makes of the same files.
pub(super) struct ObjectFilaments(Vec<ModelConfig>);

impl ObjectFilaments {
    pub(super) fn of(model: Option<&Model>) -> Self {
        Self(model.into_iter().flat_map(|model| &model.objects).map(|object| ModelConfig::clone(&object.config)).collect())
    }

    pub(super) fn given(&self, mut model: Model) -> Model {
        for (object, config) in model.objects.iter_mut().zip(&self.0) {
            for key in config.keys() {
                if let Some(option) = config.option(&key) {
                    object.config.set_key_value(&key, option.clone());
                }
            }
        }
        model
    }
}
