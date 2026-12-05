//! ISO 2553-oriented weld-symbol semantics and lightweight SVG preview.
//! The model keeps symbol semantics separate from any particular drawing backend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Iso2553System { A, B }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SymbolSide { Arrow, Other }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldSymbolKind { Fillet, SquareGroove, VGroove, BevelGroove, UGroove, JGroove, Plug, Slot }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContourSymbol { None, Flush, Convex, Concave }

#[derive(Clone, Debug, PartialEq)]
pub struct Iso2553WeldSymbol {
    pub system: Iso2553System,
    pub side: SymbolSide,
    pub kind: WeldSymbolKind,
    pub size_mm: Option<f64>,
    pub length_mm: Option<f64>,
    pub pitch_mm: Option<f64>,
    pub contour: ContourSymbol,
    pub all_around: bool,
    pub field_weld: bool,
    pub tail_text: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SymbolValidationError { InvalidSize, InvalidLength, InvalidPitch, PitchWithoutLength }

impl Iso2553WeldSymbol {
    pub fn validate(&self) -> Result<(), SymbolValidationError> {
        if self.size_mm.is_some_and(|v| !v.is_finite() || v <= 0.0) { return Err(SymbolValidationError::InvalidSize); }
        if self.length_mm.is_some_and(|v| !v.is_finite() || v <= 0.0) { return Err(SymbolValidationError::InvalidLength); }
        if self.pitch_mm.is_some_and(|v| !v.is_finite() || v <= 0.0) { return Err(SymbolValidationError::InvalidPitch); }
        if self.pitch_mm.is_some() && self.length_mm.is_none() { return Err(SymbolValidationError::PitchWithoutLength); }
        Ok(())
    }

    /// Render a review/preview symbol. Production drawings should place this
    /// semantic symbol through the drawing scale and annotation layout engine.
    pub fn to_svg(&self) -> Result<String, SymbolValidationError> {
        self.validate()?;
        let reference_y = 70.0;
        let (continuous_y, dashed_y) = match self.system {
            Iso2553System::A => (reference_y, reference_y + 13.0),
            Iso2553System::B => (reference_y + 13.0, reference_y),
        };
        let symbol_y = match (self.system, self.side) {
            (Iso2553System::A, SymbolSide::Arrow) | (Iso2553System::B, SymbolSide::Other) => continuous_y - 2.0,
            _ => dashed_y - 2.0,
        };
        let size = self.size_mm.map(|v| format_number(v)).unwrap_or_default();
        let dims = match (self.length_mm, self.pitch_mm) {
            (Some(l),Some(p)) => format!("{} ({})",format_number(l),format_number(p)),
            (Some(l),None) => format_number(l),
            _ => String::new(),
        };
        let shape = match self.kind {
            WeldSymbolKind::Fillet => format!("<path d=\"M 112 {symbol_y} L 112 {} L 132 {symbol_y} Z\" fill=\"none\" stroke=\"black\" stroke-width=\"1.6\"/>",symbol_y-17.0),
            WeldSymbolKind::SquareGroove => format!("<path d=\"M 112 {} L 112 {symbol_y} L 132 {symbol_y} L 132 {}\" fill=\"none\" stroke=\"black\" stroke-width=\"1.6\"/>",symbol_y-17.0,symbol_y-17.0),
            WeldSymbolKind::VGroove => format!("<path d=\"M 112 {} L 122 {symbol_y} L 132 {}\" fill=\"none\" stroke=\"black\" stroke-width=\"1.6\"/>",symbol_y-17.0,symbol_y-17.0),
            WeldSymbolKind::BevelGroove => format!("<path d=\"M 112 {} L 132 {symbol_y} L 132 {}\" fill=\"none\" stroke=\"black\" stroke-width=\"1.6\"/>",symbol_y-17.0,symbol_y-17.0),
            WeldSymbolKind::UGroove => format!("<path d=\"M 112 {} Q 122 {} 132 {}\" fill=\"none\" stroke=\"black\" stroke-width=\"1.6\"/>",symbol_y-17.0,symbol_y+1.0,symbol_y-17.0),
            WeldSymbolKind::JGroove => format!("<path d=\"M 112 {} L 112 {} Q 132 {} 132 {symbol_y}\" fill=\"none\" stroke=\"black\" stroke-width=\"1.6\"/>",symbol_y-17.0,symbol_y-2.0,symbol_y+1.0),
            WeldSymbolKind::Plug => format!("<circle cx=\"122\" cy=\"{}\" r=\"8\" fill=\"none\" stroke=\"black\"/>",symbol_y-8.0),
            WeldSymbolKind::Slot => format!("<rect x=\"113\" y=\"{}\" width=\"18\" height=\"9\" rx=\"4\" fill=\"none\" stroke=\"black\"/>",symbol_y-12.0),
        };
        let contour = match self.contour {
            ContourSymbol::None => String::new(),
            ContourSymbol::Flush => "<path d=\"M 112 48 L 132 48\" stroke=\"black\" fill=\"none\"/>".into(),
            ContourSymbol::Convex => "<path d=\"M 112 48 Q 122 38 132 48\" stroke=\"black\" fill=\"none\"/>".into(),
            ContourSymbol::Concave => "<path d=\"M 112 38 Q 122 48 132 38\" stroke=\"black\" fill=\"none\"/>".into(),
        };
        let tail = self.tail_text.as_deref().map(escape_xml).unwrap_or_default();
        let all_around = if self.all_around { "<circle cx=\"48\" cy=\"70\" r=\"5\" fill=\"none\" stroke=\"black\"/>" } else { "" };
        let field = if self.field_weld { "<path d=\"M 55 70 L 62 58 L 69 70 Z\" fill=\"none\" stroke=\"black\"/>" } else { "" };
        Ok(format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"360\" height=\"150\" viewBox=\"0 0 360 150\"><g stroke=\"black\" fill=\"none\" stroke-width=\"1.5\"><path d=\"M 24 70 L 320 70\"/><path d=\"M 24 83 L 320 83\" stroke-dasharray=\"5 4\"/><path d=\"M 24 70 L 8 42\"/><path d=\"M 8 42 L 18 46 L 12 51 Z\" fill=\"black\"/></g>{all_around}{field}<text x=\"80\" y=\"{}\" font-size=\"12\">{size}</text>{shape}{contour}<text x=\"145\" y=\"{}\" font-size=\"12\">{dims}</text><text x=\"230\" y=\"115\" font-size=\"11\">{}</text><text x=\"230\" y=\"130\" font-size=\"10\">{tail}</text></svg>",
            symbol_y-7.0,symbol_y+18.0,format!("{:?}",self.kind)
        ))
    }
}
fn format_number(v:f64)->String { format!("{v:.2}").trim_end_matches('0').trim_end_matches('.').to_string() }
fn escape_xml(value: &str) -> String {
    value.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
        .replace('"', "&quot;").replace('\'', "&apos;")
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample()->Iso2553WeldSymbol {
        Iso2553WeldSymbol { system:Iso2553System::A,side:SymbolSide::Arrow,kind:WeldSymbolKind::Fillet,
            size_mm:Some(6.0),length_mm:Some(50.0),pitch_mm:Some(100.0),contour:ContourSymbol::Flush,
            all_around:false,field_weld:true,tail_text:Some("WPS-01".into()) }
    }
    #[test] fn validates_and_renders_fillet_preview() {
        let svg=sample().to_svg().unwrap();
        assert!(svg.contains("<svg")); assert!(svg.contains("WPS-01")); assert!(svg.contains("50 (100)"));
    }
    #[test] fn rejects_pitch_without_length() {
        let mut s=sample(); s.length_mm=None;
        assert_eq!(s.validate(),Err(SymbolValidationError::PitchWithoutLength));
    }
    #[test] fn rejects_non_positive_size() {
        let mut s=sample(); s.size_mm=Some(0.0);
        assert_eq!(s.validate(),Err(SymbolValidationError::InvalidSize));
    }
    #[test] fn escapes_user_tail_text_for_svg() {
        let mut s=sample(); s.tail_text=Some("WPS <A&B>".into());
        let svg=s.to_svg().unwrap();
        assert!(svg.contains("WPS &lt;A&amp;B&gt;"));
        assert!(!svg.contains("WPS <A&B>"));
    }
}
