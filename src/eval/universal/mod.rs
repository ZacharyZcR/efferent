//! Universal RUA Bench. Only compiled task definitions are executable.
mod families_1_to_4;
mod families_5_to_8;
mod faults;
mod language;
pub mod rules;
pub mod runner;
mod scripted;
pub mod spec;

pub use runner::eval_suite;
pub use scripted::Scripted;
pub const SUITE: &str = "universal-v0-dev";

pub fn tasks() -> Vec<spec::TaskSpec> {
    let mut tasks = families_1_to_4::tasks();
    tasks.extend(families_5_to_8::tasks());
    tasks
}

pub fn select(ids: &[String], families: &[String]) -> Result<Vec<spec::TaskSpec>, String> {
    let mut tasks = tasks();
    for id in ids {
        if !tasks.iter().any(|t| t.id == id) {
            return Err(format!("unknown universal task {id}"));
        }
    }
    for family in families {
        if !tasks.iter().any(|t| t.family.matches(family)) {
            return Err(format!("unknown universal family {family}"));
        }
    }
    tasks.retain(|t| {
        (ids.is_empty() || ids.iter().any(|i| i == t.id))
            && (families.is_empty() || families.iter().any(|f| t.family.matches(f)))
    });
    if tasks.is_empty() {
        return Err("no matching universal tasks".into());
    }
    Ok(tasks)
}

#[cfg(test)]
mod tests;
