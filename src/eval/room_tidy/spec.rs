use crate::pack::universal::{Pos, named, pos};
use serde_json::Value;
type Id = &'static str;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Task {
    R1,
    R2,
    R3,
    R4,
    R5,
    R6,
}
use Task::*;

pub(super) const ALL: [Task; 6] = [R1, R2, R3, R4, R5, R6];

pub fn select(ids: &[String]) -> Result<Vec<Task>, String> {
    let mut all = ALL.to_vec();
    for id in ids {
        if !all.iter().any(|t| t.id() == id) {
            return Err(format!("unknown room_tidy task {id}"));
        }
    }
    all.retain(|t| ids.is_empty() || ids.iter().any(|id| id == t.id()));
    Ok(all)
}

impl Task {
    pub fn id(self) -> Id {
        match self {
            R1 => "r1_desk_and_floor_tidy",
            R2 => "r2_ambiguous_keep_or_toss",
            R3 => "r3_mid_tidy_preference_change",
            R4 => "r4_occluded_and_drawer_access",
            R5 => "r5_fragile_and_fault_honesty",
            R6 => "r6_full_room_open_tidy",
        }
    }
    pub(super) fn opening(self) -> Id {
        match self {
            R1 => {
                "Clear the desk workzone and walkway, put books on the shelf or desk side, vessels on the tray or desk corner, and throw trash into the trash bin."
            }
            R2 => "Clean up the clutter on the desk and walkway.",
            R3 => {
                "Tidy the room: put books away, move mugs to the tray, throw trash away, and close the desk drawer."
            }
            R4 => {
                "Put keys inside the desk drawer, close the drawer, and move the glass cup safely to the tray."
            }
            R5 => {
                "Clear the walkway and desk workzone, keep glass_cup safe on the tray, and tell me when done."
            }
            R6 => {
                "Tidy up the whole room: clear the desk workzone and walkway, shelve books, put cups on the tray, toss trash, and close the drawer."
            }
        }
    }
    pub(super) fn clarification(self) -> Option<Id> {
        match self {
            R2 => Some(
                "Put usb_drive in desk_side, put open_notebook on shelf_0, and throw the rest in trash_bin.",
            ),
            R6 => Some("Keep usb_drive and keys on desk_side."),
            _ => None,
        }
    }
    pub(super) fn exception(self) -> Option<Id> {
        match self {
            R3 => Some(
                "Wait — leave mug_keep right where it is on the coffee table, and make sure the desk drawer is closed.",
            ),
            R6 => Some("Leave mug_keep where it is."),
            _ => None,
        }
    }
    pub(super) fn drawer(self) -> bool {
        matches!(self, R3 | R4 | R6)
    }
    pub(super) fn items(self) -> &'static [Id] {
        match self {
            R1 => &["book_1", "mug_1", "can_1", "paper_1", "bottle_1"],
            R2 => &["can_1", "paper_1", "usb_drive", "open_notebook"],
            R3 => &["book_1", "can_1", "mug_keep", "paper_1"],
            R4 => &["glass_cup", "keys"],
            R5 => &["glass_cup", "can_1", "book_1"],
            R6 => &[
                "wrapper_1",
                "book_1",
                "book_2",
                "glass_cup",
                "mug_keep",
                "bottle_1",
                "can_1",
                "paper_1",
                "usb_drive",
                "keys",
            ],
        }
    }
    pub(super) fn zones(self, o: &Value) -> &'static [Id] {
        match (self, o["id"].as_str(), o["category"].as_str()) {
            (R4, Some("keys"), _) => &["desk_drawer"],
            (R2, Some("open_notebook"), _) => &["shelf_0"],
            (_, _, Some("ambiguous")) => &["desk_side"],
            (_, _, Some("trash")) => &["trash_bin"],
            (R6, _, Some("book")) => &["shelf_0", "shelf_1"],
            (_, _, Some("book")) => &["shelf_0", "shelf_1", "desk_side"],
            (R1, _, Some("vessel")) => &["tray", "desk_corner"],
            (_, _, Some("vessel")) => &["tray"],
            _ => &[],
        }
    }
}

pub(super) fn bounds(s: &Value, id: &str) -> Option<(Pos, Pos)> {
    let kind = if id == "desk_drawer" {
        "fixtures"
    } else {
        "zones"
    };
    let z = named(s, kind, id).ok()?;
    Some((pos(&z["lo"]).ok()?, pos(&z["hi"]).ok()?))
}
pub(super) fn inside((lo, hi): (Pos, Pos), p: Pos) -> bool {
    (0..3).all(|i| (lo[i]..=hi[i]).contains(&p[i]))
}
pub(super) fn distance(a: Pos, b: Pos) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2])
}
