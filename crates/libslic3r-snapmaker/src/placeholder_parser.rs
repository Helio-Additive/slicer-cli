//! Snapmaker Orca's `PlaceholderParser.cpp`: the custom G-code language with `local` and `global` variables, vector
//! variables, `interpolate_table`, `one_of` and `{if ... then ...}`. Every line number is of
//! `references/SnapmakerOrca/src/libslic3r/PlaceholderParser.cpp`.
//!
//! FIDELITY-NOTE: the Boost.Spirit grammar `client::macro_processor` is a hand-written parser here, as Bambu Studio's
//! is in `libslic3r::placeholder_parser`, whose module documentation says what its methods keep of the Qi
//! components: which iterator a component moves when it fails, when a sequence commits, and the tag an expectation
//! failure carries. What is different in this engine's grammar:
//! - the skipper is `ascii_char_skipper_parser`: blanks, tabs and line ends, and an exception for anything that is
//!   not ASCII outside text and string literals;
//! - a branch that is not taken is still parsed, with its values empty (`MyContext::skipping()`).
//!
//! OrcaSlicer's file is a later state of the same one. What it reads differently is asked of `Language`, with the line
//! numbers of `references/OrcaSlicer/src/libslic3r/PlaceholderParser.cpp` where a line says so. Its
//! `check_inactive_branches`, which only its profile validator sets, is left out.

use libslic3r::config::{
    ConfigBase, ConfigOption, ConfigOptionBool, ConfigOptionBools, ConfigOptionDef, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts,
    ConfigOptionPercent, ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings, ConfigOptionType, ConfigurationError, DynamicConfig, FloatOrPercent,
};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::Vec2d;
use libslic3r::placeholder_parser::{
    boost_regex, cfg_err, expectation_failure, extract_int_i32, float_or_percent_is_percent, format_printf_d, format_printf_f, is_alnum, is_alpha,
    nowide_narrow_widen, range_string, real_impl_parse, strtol10, uniform_int_distribution, uniform_real_distribution, ContextData, MacroContext,
    Mt19937, PResult, PlaceholderParser, PlaceholderParserException, TResult, Throw, Utf8CharSkipperParser,
};
use libslic3r::print_config::config_def::print_config_def;
use std::cell::{Cell, Ref, RefCell};
use std::collections::BTreeSet;
use std::ops::Deref;

/// 65-71 the body of `PlaceholderParser::PlaceholderParser(const DynamicConfig *external_config)`
pub fn placeholder_parser(this: &mut PlaceholderParser<'_>) {
    this.set("version", crate::libslic3r_version::snapmaker_version().to_string());
    this.apply_env_variables();
    this.update_timestamp();
    update_user_name(this.config_writable());
}

/// 98-102 `void PlaceholderParser::update_user_name(DynamicConfig &config)`
pub fn update_user_name(config: &mut DynamicConfig) {
    let variable = |name: &str| std::env::var_os(name).map(|v| v.to_string_lossy().into_owned());
    let user = variable("USER").or_else(|| variable("USERNAME")).unwrap_or_else(|| "unknown".to_string());
    config.set_key_value("user", Box::new(ConfigOptionString::with_value(user)));
}

/// 104-110 `static inline bool opts_equal(const DynamicConfig &config_old, const DynamicConfig &config_new, const std::string &opt_key)`
pub fn opts_equal(config_old: &DynamicConfig, config_new: &DynamicConfig, opt_key: &str) -> Result<bool, ConfigurationError> {
    let opt_new = config_new.option(opt_key).expect("opts_equal: opt_new != nullptr");
    match config_old.option(opt_key) {
        Some(opt_old) if opt_new.r#type() == opt_old.r#type() => opt_new.operator_eq(opt_old),
        _ => Ok(false),
    }
}

/// Which state of the file is followed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Language {
    Snapmaker,
    Orca,
}

/// `boost::iterator_range<Iterator>`: byte offsets into the template.
type IteratorRange = (usize, usize);

/// The iterators of a default-constructed `IteratorRange`. An error reported there does not reach the user as a
/// parsing error: `process_error_message` copies the text up to it and `std::string` refuses the length.
const SINGULAR: usize = usize::MAX;

fn length_error() -> Throw {
    Throw::Exception(PlaceholderParserException::LengthError("basic_string".to_string()))
}

// ---- client::expr, 201-746 ----

/// 231-237 `enum Type` with 735-743 `union Data`
#[derive(Clone, Debug, PartialEq)]
enum Data {
    Empty,
    Bool(bool),
    Int(i32),
    Double(f64),
    Str(String),
}

/// 201-746 `struct expr`
#[derive(Clone, Debug)]
struct Expr {
    data: Data,
    /// Range of input iterators covering this expression. Used for throwing parse exceptions.
    it_range: IteratorRange,
    /// OrcaSlicer: always `None` in Snapmaker Orca's language.
    deferred: Deferred,
}

/// OrcaSlicer 315 `enum class Deferred : unsigned char { None, Value, Text }`: a deferred string is either one deferred
/// value or text that contains at least one.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Deferred {
    None,
    Value,
    Text,
}

#[derive(Clone, Copy)]
enum Function2ParamsType {
    Min,
    Max,
}

impl Expr {
    fn new() -> Self {
        Expr::with(Data::Empty, (SINGULAR, SINGULAR))
    }
    fn with(data: Data, it_range: IteratorRange) -> Self {
        Expr { data, it_range, deferred: Deferred::None }
    }
    fn is_empty(&self) -> bool {
        self.data == Data::Empty
    }
    fn is_int(&self) -> bool {
        matches!(self.data, Data::Int(_))
    }
    fn is_double(&self) -> bool {
        matches!(self.data, Data::Double(_))
    }
    /// 239
    fn numeric_type(&self) -> bool {
        self.is_int() || self.is_double()
    }
    /// 223-229 `reset()`: the range stays.
    fn reset(&mut self) {
        self.data = Data::Empty;
        self.deferred = Deferred::None;
    }
    fn b(&self) -> bool {
        matches!(self.data, Data::Bool(true))
    }
    fn i(&self) -> i32 {
        match self.data {
            Data::Int(i) => i,
            _ => 0,
        }
    }
    /// 249 `int as_i() const`: `int(double)` saturates, as the arm64 conversion does.
    fn as_i(&self) -> i32 {
        match self.data {
            Data::Double(d) => d as i32,
            _ => self.i(),
        }
    }
    /// 250 `int as_i_rounded() const`
    fn as_i_rounded(&self) -> i32 {
        match self.data {
            Data::Double(d) => d.round() as i32,
            _ => self.i(),
        }
    }
    /// 255 `double as_d() const`
    fn as_d(&self) -> f64 {
        match self.data {
            Data::Double(d) => d,
            _ => self.i() as f64,
        }
    }

    /// 277-304 `std::string to_string() const`
    fn to_string(&self) -> String {
        match &self.data {
            // Inside an if / else block to be skipped.
            Data::Empty => String::new(),
            Data::Bool(b) => if *b { "true" } else { "false" }.to_string(),
            Data::Int(i) => i.to_string(),
            // ostringstream default converter produces no trailing zeros after the decimal point.
            Data::Double(d) => libslic3r::config::ostream_double(*d),
            Data::Str(s) => s.clone(),
        }
    }

    /// 310-326 `expr unary_minus(const Iterator start_pos) const`
    fn unary_minus(&self, start_pos: usize) -> TResult<Expr> {
        let it_range = (start_pos, self.it_range.1);
        match self.data {
            // Inside an if / else block to be skipped.
            Data::Empty => Ok(Expr::new()),
            Data::Int(i) => Ok(Expr::with(Data::Int(i.wrapping_neg()), it_range)),
            Data::Double(d) => Ok(Expr::with(Data::Double(-d), it_range)),
            _ => Err(self.throw_exception("Cannot apply unary minus operator.")),
        }
    }

    /// 328-344 `expr unary_integer(const Iterator start_pos) const`
    fn unary_integer(&self, start_pos: usize) -> TResult<Expr> {
        match self.data {
            Data::Empty => Ok(Expr::new()),
            Data::Int(_) | Data::Double(_) => Ok(Expr::with(Data::Int(self.as_i()), (start_pos, self.it_range.1))),
            _ => Err(self.throw_exception("Cannot convert to integer.")),
        }
    }

    /// 346-362 `expr round(const Iterator start_pos) const`
    fn round(&self, start_pos: usize) -> TResult<Expr> {
        match self.data {
            Data::Empty => Ok(Expr::new()),
            Data::Int(_) | Data::Double(_) => Ok(Expr::with(Data::Int(self.as_i_rounded()), (start_pos, self.it_range.1))),
            _ => Err(self.throw_exception("Cannot round a non-numeric value.")),
        }
    }

    /// OrcaSlicer 445-458 `expr floor(const Iterator start_pos) const`: an empty value, in a block to be skipped, throws too.
    fn floor(&self, start_pos: usize) -> TResult<Expr> {
        self.integer_of(start_pos, f64::floor, "Cannot floor a non-numeric value.")
    }

    /// OrcaSlicer 460-473 `expr ceil(const Iterator start_pos) const`
    fn ceil(&self, start_pos: usize) -> TResult<Expr> {
        self.integer_of(start_pos, f64::ceil, "Cannot ceil a non-numeric value.")
    }

    fn integer_of(&self, start_pos: usize, fun: fn(f64) -> f64, err_msg: &str) -> TResult<Expr> {
        let value = match self.data {
            Data::Int(i) => i,
            Data::Double(d) => fun(d) as i32,
            _ => return Err(self.throw_exception(err_msg)),
        };
        Ok(Expr::with(Data::Int(value), (start_pos, self.it_range.1)))
    }

    /// 364-378 `expr unary_not(const Iterator start_pos) const`
    fn unary_not(&self, start_pos: usize) -> TResult<Expr> {
        match self.data {
            Data::Empty => Ok(Expr::new()),
            Data::Bool(b) => Ok(Expr::with(Data::Bool(!b), (start_pos, self.it_range.1))),
            _ => Err(self.throw_exception("Cannot apply a not operator.")),
        }
    }

    /// 380-402 `expr &operator+=(const expr &rhs)`
    fn add_assign(&mut self, rhs: &Expr) -> TResult<()> {
        if self.is_empty() {
            // Inside an if / else block to be skipped.
        } else if self.deferred == Deferred::Value && (!matches!(rhs.data, Data::Str(_)) || rhs.deferred == Deferred::Value) {
            // OrcaSlicer 495-497: a deferred value added to a number or to another deferred value is meant as a sum.
            self.throw_if_deferred()?;
        } else if rhs.deferred == Deferred::Value && !matches!(self.data, Data::Str(_)) {
            rhs.throw_if_deferred()?;
        } else if let Data::Str(s) = &mut self.data {
            // Convert the right hand side to string and append.
            s.push_str(&rhs.to_string());
            if self.deferred() || rhs.deferred() {
                self.deferred = Deferred::Text;
            }
        } else if let Data::Str(s) = &rhs.data {
            // Conver the left hand side to string, append rhs.
            self.data = Data::Str(self.to_string() + s);
            if rhs.deferred() {
                self.deferred = Deferred::Text;
            }
        } else {
            let err_msg = "Cannot add non-numeric types.";
            self.throw_if_not_numeric(err_msg)?;
            rhs.throw_if_not_numeric(err_msg)?;
            self.data = if self.is_double() || rhs.is_double() {
                Data::Double(self.as_d() + rhs.as_d())
            } else {
                Data::Int(self.i().wrapping_add(rhs.i()))
            };
        }
        self.it_range.1 = rhs.it_range.1;
        Ok(())
    }

    /// 404-421 `operator-=`, 423-440 `operator*=`
    fn arithmetic(&mut self, rhs: &Expr, err_msg: &str, d: fn(f64, f64) -> f64, i: fn(i32, i32) -> i32) -> TResult<()> {
        if self.is_empty() {
            // Inside an if / else block to be skipped.
            return Ok(());
        }
        self.throw_if_not_numeric(err_msg)?;
        rhs.throw_if_not_numeric(err_msg)?;
        self.data = if self.is_double() || rhs.is_double() {
            Data::Double(d(self.as_d(), rhs.as_d()))
        } else {
            Data::Int(i(self.i(), rhs.i()))
        };
        self.it_range.1 = rhs.it_range.1;
        Ok(())
    }
    fn sub_assign(&mut self, rhs: &Expr) -> TResult<()> {
        self.arithmetic(rhs, "Cannot subtract non-numeric types.", |a, b| a - b, i32::wrapping_sub)
    }
    fn mul_assign(&mut self, rhs: &Expr) -> TResult<()> {
        self.arithmetic(rhs, "Cannot multiply with non-numeric type.", |a, b| a * b, i32::wrapping_mul)
    }

    /// 442-460 `operator/=`, 462-480 `operator%=`
    fn division(&mut self, rhs: &Expr, d: fn(f64, f64) -> f64, i: fn(i32, i32) -> i32) -> TResult<()> {
        if self.is_empty() {
            // Inside an if / else block to be skipped.
            return Ok(());
        }
        self.throw_if_not_numeric("Cannot divide a non-numeric type.")?;
        rhs.throw_if_not_numeric("Cannot divide with a non-numeric type.")?;
        if rhs.as_d() == 0.0 {
            return Err(rhs.throw_exception("Division by zero"));
        }
        self.arithmetic(rhs, "", d, i)
    }
    fn div_assign(&mut self, rhs: &Expr) -> TResult<()> {
        self.division(rhs, |a, b| a / b, i32::wrapping_div)
    }
    fn rem_assign(&mut self, rhs: &Expr) -> TResult<()> {
        self.division(rhs, |a, b| a % b, i32::wrapping_rem)
    }

    /// 482-487 `static void to_string2(expr &self, std::string &out)`: `out` is the empty string before.
    fn to_string2(&self) -> String {
        self.to_string()
    }

    /// 489-497 `static void evaluate_boolean(expr &self, bool &out)`
    fn evaluate_boolean(&self, out: &mut bool) -> TResult<()> {
        match self.data {
            // Inside an if / else block to be skipped
            Data::Empty => {}
            Data::Bool(b) => *out = b,
            _ => return Err(self.throw_exception("Not a boolean expression")),
        }
        Ok(())
    }

    /// 499-505 `static void evaluate_boolean_to_string(expr &self, std::string &out)`
    fn evaluate_boolean_to_string(&self) -> TResult<String> {
        match self.data {
            Data::Bool(_) => Ok(self.to_string()),
            _ => Err(self.throw_exception("Not a boolean expression")),
        }
    }

    /// 507-550 `static void compare_op(expr &lhs, expr &rhs, char op, bool invert)`
    /// Is lhs==rhs? Store the result into lhs.
    fn compare_op(lhs: &mut Expr, rhs: &Expr, op: char, invert: bool) -> TResult<()> {
        if lhs.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        lhs.throw_if_deferred()?;
        rhs.throw_if_deferred()?;
        let cannot_compare = || expectation_failure(lhs.it_range.0, rhs.it_range.1, "*Cannot compare the types.");
        let value = if lhs.numeric_type() && rhs.numeric_type() {
            // Both types are numeric.
            let double = lhs.is_double() || rhs.is_double();
            match op {
                '=' if double => (lhs.as_d() - rhs.as_d()).abs() < 1e-8,
                '=' => lhs.i() == rhs.i(),
                '<' if double => lhs.as_d() < rhs.as_d(),
                '<' => lhs.i() < rhs.i(),
                _ if double => lhs.as_d() > rhs.as_d(),
                _ => lhs.i() > rhs.i(),
            }
        } else if let (Data::Bool(l), Data::Bool(r)) = (&lhs.data, &rhs.data) {
            // Both type are bool.
            if op != '=' {
                return Err(cannot_compare());
            }
            l == r
        } else if matches!(lhs.data, Data::Str(_)) || matches!(rhs.data, Data::Str(_)) {
            // One type is string, the other could be converted to string.
            let (l, r) = (lhs.to_string(), rhs.to_string());
            match op {
                '=' => l == r,
                '<' => l < r,
                _ => l > r,
            }
        } else {
            return Err(cannot_compare());
        };
        lhs.data = Data::Bool(value != invert);
        Ok(())
    }

    /// 576-612 `static void function_2params(expr &param1, expr &param2, Function2ParamsType fun)`
    /// Store the result into param1.
    fn function_2params(param1: &mut Expr, param2: &Expr, fun: Function2ParamsType) -> TResult<()> {
        if param1.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        param1.throw_if_not_numeric("Not a numeric type.")?;
        param2.throw_if_not_numeric("Not a numeric type.")?;
        param1.data = if param1.is_double() || param2.is_double() {
            // std::min / std::max: `(b < a) ? b : a` / `(a < b) ? b : a`.
            let (a, b) = (param1.as_d(), param2.as_d());
            let second = match fun {
                Function2ParamsType::Min => b < a,
                Function2ParamsType::Max => a < b,
            };
            Data::Double(if second { b } else { a })
        } else {
            let (a, b) = (param1.as_i(), param2.as_i());
            Data::Int(match fun {
                Function2ParamsType::Min => a.min(b),
                Function2ParamsType::Max => a.max(b),
            })
        };
        Ok(())
    }

    /// 617-630 `static void random(expr &param1, expr &param2, std::mt19937 &rng)`
    /// Store the result into param1.
    fn random(param1: &mut Expr, param2: &Expr, rng: &mut Mt19937) -> TResult<()> {
        if param1.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        param1.throw_if_not_numeric("Not a numeric type.")?;
        param2.throw_if_not_numeric("Not a numeric type.")?;
        param1.data = if param1.is_double() || param2.is_double() {
            Data::Double(uniform_real_distribution(param1.as_d(), param2.as_d(), rng))
        } else {
            Data::Int(uniform_int_distribution(param1.as_i(), param2.as_i(), rng))
        };
        Ok(())
    }

    /// 632-659 `template<bool leading_zeros> static void digits(expr &param1, expr &param2, expr &param3)`
    /// Store the result into param1. param3 is optional.
    fn digits(param1: &mut Expr, param2: &Expr, param3: &Expr, leading_zeros: bool) -> TResult<()> {
        if param1.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        param1.throw_if_not_numeric("Not a numeric type.")?;
        if !param2.is_int() {
            return Err(param2.throw_exception("digits: second parameter must be integer"));
        }
        let has_decimals = !param3.is_empty();
        if has_decimals && !param3.is_int() {
            return Err(param3.throw_exception("digits: third parameter must be integer"));
        }
        let ndigits = param2.as_i().clamp(0, 64);
        param1.data = Data::Str(if has_decimals {
            // Format as double.
            format_printf_f(param1.as_d(), ndigits, param3.as_i().clamp(0, 64), leading_zeros)
        } else {
            // Format as int.
            format_printf_d(param1.as_i_rounded(), ndigits, leading_zeros)
        });
        Ok(())
    }

    /// 661-686 `static void regex_op(const expr &lhs, IteratorRange &rhs, char op, expr &out)`: the value for `out`,
    /// `None` inside an if / else block to be skipped. `rhs` covers the pattern and its two slashes.
    fn regex_op(lhs: &Expr, src: &[u8], rhs: IteratorRange, op: char) -> TResult<Option<bool>> {
        let subject = match &lhs.data {
            Data::Empty => return Ok(None),
            Data::Str(s) => s,
            _ => return Err(lhs.throw_exception("Left hand side of a regex match must be a string.")),
        };
        lhs.throw_if_deferred()?;
        match boost_regex::regex_match(subject.as_bytes(), &src[rhs.0 + 1..rhs.1 - 1]) {
            Ok(result) => Ok(Some(result != (op == '!'))),
            // Syntax error in the regular expression
            Err(what) => Err(expectation_failure(rhs.0, rhs.1, &format!("*Regular expression compilation failed: {what}"))),
        }
    }

    /// 688-689 `regex_matches`, `regex_doesnt_match`
    fn regex_assign(lhs: &mut Expr, src: &[u8], rhs: IteratorRange, op: char) -> TResult<()> {
        if let Some(result) = Expr::regex_op(lhs, src, rhs, op)? {
            lhs.data = Data::Bool(result);
        }
        Ok(())
    }

    /// OrcaSlicer 783-802 `static void regex_replace(expr &subject, IteratorRange &pattern, expr &replacement)`: replace
    /// every match of the regular expression `pattern` in the string `subject` with `replacement`.
    fn regex_replace(subject: &mut Expr, src: &[u8], pattern: IteratorRange, replacement: &Expr) -> TResult<()> {
        if subject.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        subject.throw_if_deferred()?;
        let Data::Str(text) = &subject.data else {
            return Err(subject.throw_exception("regex_replace() first parameter must be a string."));
        };
        match boost_regex::regex_replace(text.as_bytes(), &src[pattern.0 + 1..pattern.1 - 1], replacement.to_string().as_bytes()) {
            Ok(result) => {
                subject.data = Data::Str(String::from_utf8_lossy(&result).into_owned());
                Ok(())
            }
            // Syntax error in the regular expression
            Err(what) => Err(expectation_failure(pattern.0, pattern.1, &format!("*Regular expression compilation failed: {what}"))),
        }
    }

    /// 694-719 `template<bool RegEx> static void one_of_test(const expr &match, const expr &pattern, expr &out)`
    fn one_of_test(match_: &Expr, pattern: &Expr, out: &mut Expr, regex: bool) -> TResult<()> {
        if match_.is_empty() {
            // Inside an if / else block to be skipped
            out.reset();
            return Ok(());
        }
        if out.b() {
            return Ok(());
        }
        match_.throw_if_deferred()?;
        pattern.throw_if_deferred()?;
        let Data::Str(subject) = &match_.data else {
            return Err(match_.throw_exception("one_of(): First parameter (the string to match against) has to be a string value"));
        };
        let Data::Str(pattern_str) = &pattern.data else {
            return Err(match_.throw_exception("one_of(): Pattern has to be a string value"));
        };
        out.data = Data::Bool(if regex {
            boost_regex::regex_match(subject.as_bytes(), pattern_str.as_bytes())
                // Syntax error in the regular expression
                .map_err(|_| pattern.throw_exception("Regular expression compilation failed"))?
        } else {
            subject == pattern_str
        });
        Ok(())
    }

    /// 720-731 `static void one_of_test_regex(const expr &match, IteratorRange &pattern, expr &out)`
    fn one_of_test_regex(match_: &Expr, src: &[u8], pattern: IteratorRange, out: &mut Expr) -> TResult<()> {
        if match_.is_empty() {
            // Inside an if / else block to be skipped
            out.reset();
            return Ok(());
        }
        if !out.b() {
            if !matches!(match_.data, Data::Str(_)) {
                return Err(match_.throw_exception("one_of(): First parameter (the string to match against) has to be a string value"));
            }
            if let Some(result) = Expr::regex_op(match_, src, pattern, '=')? {
                out.data = Data::Bool(result);
            }
        }
        Ok(())
    }

    /// 733-746 `static void logical_op(expr &lhs, expr &rhs, char op)`
    fn logical_op(lhs: &mut Expr, rhs: &Expr, op: char, language: Language) -> TResult<()> {
        if lhs.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        lhs.throw_if_deferred()?;
        rhs.throw_if_deferred()?;
        let (Data::Bool(l), Data::Bool(r)) = (&lhs.data, &rhs.data) else {
            let message = match language {
                Language::Snapmaker => "*Cannot apply logical operation to non-boolean operators.",
                // 857
                Language::Orca => "*Cannot apply logical operation to non-boolean operands.",
            };
            return Err(expectation_failure(lhs.it_range.0, rhs.it_range.1, message));
        };
        lhs.data = Data::Bool(if op == '|' { *l || *r } else { *l && *r });
        Ok(())
    }

    /// 750-754 `void throw_exception(const char *message) const`
    fn throw_exception(&self, message: &str) -> Throw {
        // OrcaSlicer 869-876: the deferred message for a type error on a deferred value, since it holds a tag in place of
        // the value.
        let message = if self.deferred() {
            "This value is known only after the G-code is generated. It can be printed, but not used in a calculation or a comparison."
        } else {
            message
        };
        expectation_failure(self.it_range.0, self.it_range.1, &format!("*{message}"))
    }

    /// 756-760 `void throw_if_not_numeric(const char *message) const`
    fn throw_if_not_numeric(&self, message: &str) -> TResult<()> {
        if self.numeric_type() {
            Ok(())
        } else {
            Err(self.throw_exception(message))
        }
    }

    /// OrcaSlicer 316 `bool deferred() const`
    fn deferred(&self) -> bool {
        self.deferred != Deferred::None
    }

    /// OrcaSlicer 884-888 `void throw_if_deferred() const`
    fn throw_if_deferred(&self) -> TResult<()> {
        if self.deferred() {
            Err(self.throw_exception(""))
        } else {
            Ok(())
        }
    }
}

// ---- client::MyContext, 799-1623 ----

/// `const ConfigOption*` of 181-195 `struct OptWithPos` and of 1226-1230 `struct NewOldVariable`. A variable a
/// template may write is named by the dictionary that holds it: nothing removes it while the template runs.
#[derive(Clone)]
enum OptPtr<'c> {
    /// `nullptr`: inside an if / else block to be skipped, or a variable that does not exist yet.
    Null,
    Const(&'c dyn ConfigOption),
    Output(String),
    Global(String),
    Local(String),
}

/// 181-195 `struct OptWithPos`
#[derive(Clone)]
struct OptWithPos<'c> {
    opt: OptPtr<'c>,
    writable: bool,
    /// -1 means it is a scalar variable, or it is a vector variable and index was not assigned yet or the whole
    /// vector is considered.
    index: i32,
    it_range: IteratorRange,
}

impl OptWithPos<'_> {
    fn has_index(&self) -> bool {
        self.index != -1
    }
}

/// 1226-1230 `struct NewOldVariable`: reference to an existing symbol, or a name of a new symbol.
struct NewOldVariable<'c> {
    name: String,
    it_range: IteratorRange,
    opt: OptPtr<'c>,
}

/// `*opt` of an `OptPtr`.
enum OptRef<'b> {
    Const(&'b dyn ConfigOption),
    Writable(Ref<'b, dyn ConfigOption>),
}

impl Deref for OptRef<'_> {
    type Target = dyn ConfigOption;
    fn deref(&self) -> &Self::Target {
        match self {
            OptRef::Const(opt) => *opt,
            OptRef::Writable(opt) => &**opt,
        }
    }
}

/// OrcaSlicer's PrintConfig.cpp 97-124 `filament_extruder_override_keys`
const FILAMENT_EXTRUDER_OVERRIDE_KEYS: [&str; 19] = [
    "filament_retraction_length", "filament_z_hop", "filament_z_hop_types", "filament_retract_lift_above", "filament_retract_lift_below",
    "filament_retract_lift_enforce", "filament_retraction_speed", "filament_deretraction_speed", "filament_retract_restart_extra",
    "filament_retraction_minimum_travel", "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange",
    "filament_wipe_distance", "filament_retract_when_changing_layer", "filament_wipe", "filament_retract_before_wipe",
    "filament_retract_after_wipe", "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut",
];

/// 799-1623 `struct MyContext : public ConfigOptionResolver`
struct MyContext<'a> {
    /// Config provided as a parameter to PlaceholderParser invocation, overriding PlaceholderParser stored config.
    external_config: Option<&'a DynamicConfig>,
    /// Config stored inside PlaceholderParser.
    config: &'a DynamicConfig,
    /// Config provided as a parameter to PlaceholderParser invocation, evaluated after the two configs above.
    config_override: Option<&'a DynamicConfig>,
    /// Config provided as a parameter to PlaceholderParser invocation, containing variables that will be read out
    /// and processed by the PlaceholderParser callee.
    config_outputs: Option<RefCell<&'a mut DynamicConfig>>,
    /// `context_data->global_config`
    global_config: Option<RefCell<&'a mut DynamicConfig>>,
    /// Local variables, read / write
    config_local: RefCell<DynamicConfig>,
    current_extruder_id: Cell<usize>,
    /// Random number generator.
    context_data: Option<RefCell<&'a mut ContextData>>,
    /// If false, the macro_processor will evaluate a full macro.
    /// If true, the macro processor will evaluate just a boolean condition using the full expressive power of the macro processor.
    just_boolean_expression: bool,
    error_message: RefCell<String>,
    /// For skipping execution of inactive conditional branches.
    m_depth_suppressed: Cell<i32>,
    language: Language,
    /// OrcaSlicer 945: tags of `PlaceholderParser::set_deferred()`, matched by value so that a copy in a variable is
    /// deferred too.
    deferred_tags: Option<&'a BTreeSet<String>>,
}

/// 1697-1722 `std::map<std::string, std::string> MyContext::tag_to_error_message`
fn tag_to_error_message(tag: &str, language: Language) -> Option<&'static str> {
    Some(match tag {
        "eoi" | "start" | "repeat" => "Unknown syntax error",
        "text" => "Invalid text.",
        "text_block" => "Invalid text block.",
        "macro" => "Invalid macro.",
        "if_else_output" => "Not an {if}{else}{endif} macro.",
        "switch_output" => "Not a {switch} macro.",
        "legacy_variable_expansion" => "Expecting a legacy variable expansion format",
        "identifier" => "Expecting an identifier.",
        "conditional_expression" => "Expecting a conditional expression.",
        "logical_or_expression" | "logical_and_expression" | "bool_expr_eval" => "Expecting a boolean expression.",
        "equality_expression" | "relational_expression" | "additive_expression" | "multiplicative_expression" | "unary_expression" => {
            "Expecting an expression."
        }
        "optional_parameter" => "Expecting a closing brace or an optional parameter.",
        "one_of_list" => match language {
            Language::Snapmaker => "Expecting a list of string patterns (simple text or rexep)",
            Language::Orca => "Expecting a list of string patterns (simple text or regexp)",
        },
        "variable_reference" => "Expecting a variable reference.",
        "variable" => "Expecting a variable name.",
        "regular_expression" => "Expecting a regular expression.",
        _ => return None,
    })
}

fn vector<T: 'static>(opt: &dyn ConfigOption) -> &Vec<T> {
    opt.vector_values_any().and_then(|v| v.downcast_ref::<Vec<T>>()).expect("static_cast of a vector option by its type()")
}

/// `ConfigOptionVector<T>::get_at(i)`; the C++ reads the first element of a vector of one apart ("old version").
fn element_at<T>(values: &[T], i: usize) -> &T {
    values.get(i).unwrap_or_else(|| values.first().expect("the vector is not empty"))
}

fn vector_mut<T: 'static>(opt: &mut dyn ConfigOption) -> &mut Vec<T> {
    opt.vector_values_any_mut().and_then(|v| v.downcast_mut::<Vec<T>>()).expect("static_cast of a vector option by its type()")
}

fn scalar_mut<T: 'static>(opt: &mut dyn ConfigOption) -> &mut T {
    opt.as_any_mut().downcast_mut::<T>().expect("static_cast of a scalar option by its type()")
}

impl ConfigOptionResolver for MyContext<'_> {
    /// 855-866 `const ConfigOption* optptr(const t_config_option_key &opt_key) const override`
    fn optptr(&self, opt_key: &str) -> Option<&dyn ConfigOption> {
        self.config_override
            .and_then(|c| c.option(opt_key))
            .or_else(|| self.config.option(opt_key))
            .or_else(|| self.external_config.and_then(|c| c.option(opt_key)))
    }
}

impl<'a> MyContext<'a> {
    /// 825-829 `static void block_enter(const MyContext *ctx, const bool condition)`: entering a conditional block.
    fn block_enter(&self, condition: bool) {
        if self.skipping() || !condition {
            self.m_depth_suppressed.set(self.m_depth_suppressed.get() + 1);
        }
    }

    /// 831-839 `static void block_exit(const MyContext *ctx, const bool condition, bool &not_yet_consumed,
    /// std::string &data_in, std::string &data_out)`: exiting a conditional block.
    fn block_exit(&self, condition: bool, not_yet_consumed: &mut bool, data_in: String, data_out: &mut String) {
        if self.skipping() {
            self.m_depth_suppressed.set(self.m_depth_suppressed.get() - 1);
        } else if condition && *not_yet_consumed {
            *data_out = data_in;
            *not_yet_consumed = false;
        }
    }

    /// 840-846 `static void block_exit_ternary(const MyContext* ctx, const bool condition, expr &data_in, expr &data_out)`
    fn block_exit_ternary(&self, condition: bool, data_in: Expr, data_out: &mut Expr) {
        if self.skipping() {
            self.m_depth_suppressed.set(self.m_depth_suppressed.get() - 1);
        } else if condition {
            *data_out = data_in;
        }
    }

    /// 848 `bool skipping() const`: inside a block, which is conditionally suppressed?
    fn skipping(&self) -> bool {
        self.m_depth_suppressed.get() > 0
    }

    fn resolve_symbol(&self, opt_key: &str) -> Option<&dyn ConfigOption> {
        self.optptr(opt_key)
    }

    /// 869-878 `ConfigOption* resolve_output_symbol(const std::string &opt_key) const`
    fn resolve_output_symbol(&self, opt_key: &str) -> OptPtr<'static> {
        if self.config_outputs.as_ref().is_some_and(|c| c.borrow().option(opt_key).is_some()) {
            OptPtr::Output(opt_key.to_string())
        } else if self.has_global(opt_key) {
            OptPtr::Global(opt_key.to_string())
        } else if self.has_local(opt_key) {
            OptPtr::Local(opt_key.to_string())
        } else {
            OptPtr::Null
        }
    }

    fn has_global(&self, opt_key: &str) -> bool {
        self.global_config.as_ref().is_some_and(|c| c.borrow().option(opt_key).is_some())
    }

    fn has_local(&self, opt_key: &str) -> bool {
        self.config_local.borrow().option(opt_key).is_some()
    }

    /// The option of a pointer that is not null.
    fn get<'b>(&'b self, opt: &'b OptPtr<'_>) -> OptRef<'b> {
        fn of<'b>(config: &'b RefCell<&mut DynamicConfig>, key: &str) -> OptRef<'b> {
            OptRef::Writable(Ref::map(config.borrow(), |c| c.option(key).expect("the variable was found here")))
        }
        match opt {
            OptPtr::Null => panic!("MyContext: a null option is dereferenced"),
            OptPtr::Const(opt) => OptRef::Const(*opt),
            OptPtr::Output(key) => of(self.config_outputs.as_ref().expect("config_outputs"), key),
            OptPtr::Global(key) => of(self.global_config.as_ref().expect("global_config"), key),
            OptPtr::Local(key) => {
                OptRef::Writable(Ref::map(self.config_local.borrow(), |c| c.option(key).expect("the variable was found here")))
            }
        }
    }

    /// `const_cast<ConfigOption*>(opt)` of a writable variable.
    fn with_mut<R>(&self, opt: &OptPtr<'_>, f: impl FnOnce(&mut dyn ConfigOption) -> R) -> R {
        fn of<'b>(config: &'b mut DynamicConfig, key: &str) -> &'b mut dyn ConfigOption {
            config.optptr_mut(key, false).ok().flatten().expect("the variable was found here")
        }
        match opt {
            OptPtr::Null | OptPtr::Const(_) => panic!("MyContext: a read-only option is modified"),
            OptPtr::Output(key) => f(of(&mut self.config_outputs.as_ref().expect("config_outputs").borrow_mut(), key)),
            OptPtr::Global(key) => f(of(&mut self.global_config.as_ref().expect("global_config").borrow_mut(), key)),
            OptPtr::Local(key) => f(of(&mut self.config_local.borrow_mut(), key)),
        }
    }

    /// 879-886 `void store_new_variable(const std::string &opt_key, std::unique_ptr<ConfigOption> &&opt, bool global_variable)`
    fn store_new_variable(&self, opt_key: &str, opt: Box<dyn ConfigOption>, global_variable: bool) {
        if global_variable {
            self.global_config.as_ref().expect("global_config").borrow_mut().set_key_value(opt_key, opt);
        } else {
            self.config_local.borrow_mut().set_key_value(opt_key, opt);
        }
    }

    /// 888-929 `static void legacy_variable_expansion(const MyContext *ctx, IteratorRange &opt_key, std::string &output)`
    fn legacy_variable_expansion(&self, src: &[u8], opt_key: IteratorRange) -> TResult<String> {
        if self.skipping() {
            return Ok(String::new());
        }
        let opt_key_str = range_string(src, opt_key);
        let mut opt = self.resolve_symbol(&opt_key_str);
        let mut idx = self.current_extruder_id.get();
        if opt.is_none() {
            // Check whether this is a legacy vector indexing.
            if let Some(at) = opt_key_str.rfind('_') {
                idx = at;
                opt = self.resolve_symbol(&opt_key_str[..at]);
                if let Some(o) = opt {
                    if !o.is_vector() {
                        return Err(Self::throw_exception("Trying to index a scalar variable", opt_key));
                    }
                    let rest = &opt_key_str.as_bytes()[at + 1..];
                    let (value, consumed) = strtol10(rest);
                    idx = value as usize;
                    if consumed != rest.len() {
                        // The position is after the parsed number of characters, which may lie past the template.
                        return Err(Self::throw_exception("Invalid vector index", (opt_key.0.wrapping_add(idx).wrapping_add(1), opt_key.1)));
                    }
                }
            }
        }
        let Some(opt) = opt else {
            return Err(Self::throw_exception("Variable does not exist", opt_key));
        };
        if opt.is_scalar() {
            if opt.is_nil() {
                return Err(Self::throw_exception("Trying to reference an undefined (nil) optional variable", opt_key));
            }
            opt.serialize().map_err(cfg_err)
        } else {
            Self::serialized_element(opt, idx, opt_key)
        }
    }

    /// 916-927 and 965-971: the text of one element of a vector variable.
    fn serialized_element(opt: &dyn ConfigOption, idx: usize, opt_key: IteratorRange) -> TResult<String> {
        let vec = opt.as_vector_base().expect("a vector option is a ConfigOptionVectorBase");
        if vec.empty() {
            return Err(Self::throw_exception("Indexing an empty vector variable", opt_key));
        }
        let idx = if idx >= vec.size() { 0 } else { idx };
        if vec.is_nil_at(idx) {
            return Err(Self::throw_exception("Trying to reference an undefined (nil) element of vector of optional values", opt_key));
        }
        Ok(vec.vserialize().map_err(cfg_err)?.swap_remove(idx))
    }

    /// 931-972 `static void legacy_variable_expansion2(const MyContext *ctx, IteratorRange &opt_key, IteratorRange
    /// &opt_vector_index, std::string &output)`
    fn legacy_variable_expansion2(&self, src: &[u8], opt_key: IteratorRange, opt_vector_index: IteratorRange) -> TResult<String> {
        if self.skipping() {
            return Ok(String::new());
        }
        let opt_key_str = range_string(src, opt_key);
        // Check whether the opt_key ends with '_'.
        let opt = self.resolve_symbol(&opt_key_str).or_else(|| opt_key_str.strip_suffix('_').and_then(|key| self.resolve_symbol(key)));
        let Some(opt) = opt else {
            return Err(Self::throw_exception("Variable does not exist", opt_key));
        };
        if !opt.is_vector() {
            return Err(Self::throw_exception("Trying to index a scalar variable", opt_key));
        }
        if opt.as_vector_base().is_some_and(|vec| vec.empty()) {
            return Err(Self::throw_exception("Indexing an empty vector variable", opt_key));
        }
        let Some(opt_index) = self.resolve_symbol(&range_string(src, opt_vector_index)) else {
            return Err(Self::throw_exception("Variable does not exist", opt_key));
        };
        if opt_index.r#type() != ConfigOptionType::CoInt {
            return Err(Self::throw_exception("Indexing variable has to be integer", opt_key));
        }
        let idx = opt_index.get_int().map_err(cfg_err)?;
        if idx < 0 {
            return Err(Self::throw_exception("Negative vector index", opt_key));
        }
        Self::serialized_element(opt, idx as usize, opt_key)
    }

    /// 974-992 `static void resolve_variable(const MyContext *ctx, IteratorRange &opt_key, OptWithPos &output)`
    fn resolve_variable<'c>(&'c self, src: &[u8], opt_key: IteratorRange) -> TResult<OptWithPos<'c>> {
        let mut output = OptWithPos { opt: OptPtr::Null, writable: false, index: -1, it_range: opt_key };
        if !self.skipping() {
            let key = range_string(src, opt_key);
            if let Some(opt) = self.resolve_symbol(&key) {
                output.opt = OptPtr::Const(opt);
            } else {
                output.opt = self.resolve_output_symbol(&key);
                if matches!(output.opt, OptPtr::Null) {
                    return Err(Self::throw_exception("Not a variable name", opt_key));
                }
                output.writable = true;
            }
        }
        Ok(output)
    }

    /// 994-1012 `static void store_variable_index(const MyContext *ctx, OptWithPos &opt, int index, Iterator it_end,
    /// OptWithPos &output)`. Its last statement assigns `it_end` to the temporary `it_range.end()` returns, so the
    /// range stays the variable's name.
    fn store_variable_index<'c>(&self, mut opt: OptWithPos<'c>, index: i32) -> TResult<OptWithPos<'c>> {
        if !self.skipping() {
            let is_vector = self.get(&opt.opt).is_vector();
            opt.index = match self.language {
                Language::Snapmaker if !is_vector => return Err(Self::throw_exception("Cannot index a scalar variable", opt.it_range)),
                Language::Snapmaker if index < 0 => {
                    return Err(Self::throw_exception("Referencing a vector variable with a negative index", opt.it_range));
                }
                Language::Snapmaker => index,
                // OrcaSlicer 1157-1160: the first element if index < 0, and the index of a scalar variable is ignored;
                // this matches the behavior of BambuStudio
                Language::Orca if !is_vector => -1,
                Language::Orca => index.max(0),
            };
        }
        Ok(opt)
    }

    /// 1014-1076 `static void scalar_variable_to_expr(const MyContext *ctx, OptWithPos &opt, expr &output)`: evaluating
    /// a scalar variable into expr, all possible ConfigOption types are supported.
    fn scalar_variable_to_expr(&self, src: &[u8], opt: &OptWithPos<'_>, output: &mut Expr) -> TResult<()> {
        let value = self.get(&opt.opt);
        if value.is_nil() {
            return Err(Self::throw_exception("Trying to reference an undefined (nil) optional variable", opt.it_range));
        }
        output.data = match value.r#type() {
            ConfigOptionType::CoFloat | ConfigOptionType::CoPercent => Data::Double(value.get_float().map_err(cfg_err)?),
            ConfigOptionType::CoInt => Data::Int(value.get_int().map_err(cfg_err)?),
            ConfigOptionType::CoString => {
                Data::Str(value.as_any().downcast_ref::<ConfigOptionString>().expect("coString is a ConfigOptionString").value.clone())
            }
            ConfigOptionType::CoEnum | ConfigOptionType::CoPoint => Data::Str(value.serialize().map_err(cfg_err)?),
            ConfigOptionType::CoBool => Data::Bool(value.get_bool().map_err(cfg_err)?),
            ConfigOptionType::CoFloatOrPercent => {
                let percent = float_or_percent_is_percent(&*value);
                Data::Double(self.resolve_float_or_percent(src, opt.it_range, value.get_float().map_err(cfg_err)?, percent, None)?)
            }
            _ => return Err(Self::throw_exception("Unsupported scalar variable type", opt.it_range)),
        };
        Ok(())
    }

    /// 1028-1069, the value of a `coFloatOrPercent` option: `elem_index` is `None`. OrcaSlicer 1245-1310
    /// `resolve_float_or_percent`, one element of a `coFloatsOrPercents` option: parents that are vectors (via
    /// "ratio_over") are read at the same `elem_index`.
    ///
    /// FIDELITY-NOTE: Snapmaker Orca's 1031-1034 and 1047-1053 compute a width with Flow::extrusion_width() for a key or a
    /// parent that ends with "extrusion_width". No option of that engine does: they are "..._line_width".
    fn resolve_float_or_percent(
        &self,
        src: &[u8],
        it_range: IteratorRange,
        value: f64,
        percent: bool,
        elem_index: Option<usize>,
    ) -> TResult<f64> {
        let opt_key = range_string(src, it_range);
        let line_width = |key: &str| self.language == Language::Orca && key.ends_with("line_width");
        if line_width(&opt_key) {
            // Line width supports defaults and a complex graph of dependencies.
            return self.extrusion_width(&opt_key);
        }
        if !percent {
            // Not a percent, just return the value.
            return Ok(value);
        }
        // Resolve dependencies using the "ratio_over" link to a parent value.
        let mut opt_def: Option<&ConfigOptionDef> = print_config_def().get(&opt_key);
        let mut v = value * 0.01; // percent to ratio
        loop {
            // FIDELITY-NOTE: a variable without a definition is a null dereference in the C++; it is
            // treated as one without "ratio_over" here.
            let ratio_over = opt_def.map_or("", |d| d.ratio_over.as_str());
            let opt_parent = if ratio_over.is_empty() { None } else { self.resolve_symbol(ratio_over) };
            let Some(opt_parent) = opt_parent else {
                return Err(Self::throw_exception("FloatOrPercent variable failed to resolve the \"ratio_over\" dependencies", it_range));
            };
            if line_width(ratio_over) {
                return Ok(v * self.extrusion_width(ratio_over)?);
            }
            match (opt_parent.r#type(), elem_index) {
                (ConfigOptionType::CoFloat, _) => return Ok(v * opt_parent.get_float().map_err(cfg_err)?),
                (ConfigOptionType::CoFloatOrPercent, _) => {
                    v *= opt_parent.get_float().map_err(cfg_err)?;
                    if !float_or_percent_is_percent(opt_parent) {
                        return Ok(v);
                    }
                    v *= 0.01; // percent to ratio
                }
                // Vector parent: extract the value of the element.
                (ConfigOptionType::CoFloats, Some(elem_index)) => return Ok(v * *element_at(vector::<f64>(opt_parent), elem_index)),
                (ConfigOptionType::CoFloatsOrPercents, Some(elem_index)) => {
                    let parent_fop = element_at(vector::<FloatOrPercent>(opt_parent), elem_index);
                    if !parent_fop.percent {
                        return Ok(v * parent_fop.value);
                    }
                    v *= parent_fop.value * 0.01; // percent to ratio
                }
                _ => {}
            }
            // Continue one level up in the "ratio_over" hierarchy.
            opt_def = print_config_def().get(ratio_over);
        }
    }

    /// OrcaSlicer's Flow.cpp 75-132 `double Flow::extrusion_width(const std::string& opt_key, const ConfigOptionFloatOrPercent*
    /// opt, const ConfigOptionResolver& config, const unsigned int first_printing_extruder)`
    fn extrusion_width(&self, opt_key: &str) -> TResult<f64> {
        let missing = |dependent_opt_key: &str| {
            // 62-66 throw_on_missing_variable
            Throw::Exception(PlaceholderParserException::FlowErrorMissingVariable(format!(
                "Failed to calculate line width of {opt_key}. Cannot get value of \"{dependent_opt_key}\"."
            )))
        };
        let width = |key: &str| -> TResult<(f64, bool)> {
            let opt = self.resolve_symbol(key).filter(|opt| opt.r#type() == ConfigOptionType::CoFloatOrPercent).ok_or_else(|| missing(key))?;
            Ok((opt.get_float().map_err(cfg_err)?, float_or_percent_is_percent(opt)))
        };
        let nozzle_diameters =
            self.resolve_symbol("nozzle_diameter").filter(|opt| opt.r#type() == ConfigOptionType::CoFloats).ok_or_else(|| missing("nozzle_diameter"))?;
        let nozzle_diameter = *element_at(vector::<f64>(nozzle_diameters), self.current_extruder_id.get()) as f32;
        // ConfigOptionFloatOrPercent::get_abs_value(ratio_over)
        let abs_value = |value: f64| nozzle_diameter as f64 * value / 100.0;

        let (mut value, mut percent) = width(opt_key)?;
        if opt_key == "bridge_line_width" {
            let bridge_width = if percent { abs_value(value) } else { value };
            if bridge_width > 0.0 {
                return Ok(bridge_width);
            }
            width("internal_solid_infill_line_width")?;
            return self.extrusion_width("internal_solid_infill_line_width");
        }
        if value == 0.0 {
            // The role specific extrusion width value was set to zero, try the role non-specific extrusion width.
            (value, percent) = width("line_width")?;
        }
        if percent {
            return Ok(abs_value(value));
        }
        if value == 0.0 {
            // If user left option to 0, calculate a sane default width.
            let role = match opt_key {
                "inner_wall_line_width" | "line_width" | "initial_layer_line_width" => FlowRole::Perimeter,
                "outer_wall_line_width" => FlowRole::ExternalPerimeter,
                "sparse_infill_line_width" => FlowRole::Infill,
                "internal_solid_infill_line_width" => FlowRole::SolidInfill,
                "top_surface_line_width" => FlowRole::TopSolidInfill,
                "support_line_width" => FlowRole::SupportMaterial,
                _ => {
                    return Err(Throw::Exception(PlaceholderParserException::RuntimeError(
                        "opt_key_to_flow_role: invalid argument".to_string(),
                    )))
                }
            };
            return Ok(Flow::auto_extrusion_width(role, nozzle_diameter as f64));
        }
        Ok(value)
    }

    /// OrcaSlicer 950-961 `size_t get_extruder_id() const`: `current_extruder_id` is the filament's.
    fn get_extruder_id(&self) -> usize {
        let current_extruder_id = self.current_extruder_id.get();
        if let Some(filament_map) = self.external_config.and_then(|c| c.option("filament_map")).filter(|o| o.r#type() == ConfigOptionType::CoInts) {
            if let Some(&extruder_id) = vector::<i32>(filament_map).get(current_extruder_id) {
                // filament_map is 1-based (1 = Extruder 0, 2 = Extruder 1, etc.)
                if extruder_id > 0 {
                    return (extruder_id - 1) as usize;
                }
            }
        }
        current_extruder_id
    }

    /// OrcaSlicer 1311-1349: the element a vector variable stands for when its index is left out.
    fn vector_without_index_to_expr(&self, src: &[u8], opt: &OptWithPos<'_>, value: &dyn ConfigOption) -> TResult<Data> {
        let not_a_scalar = "Referencing a vector variable when scalar is expected";
        if self.language == Language::Snapmaker {
            return Err(Self::throw_exception(not_a_scalar, opt.it_range));
        }
        let opt_key = range_string(src, opt.it_range);
        let per_filament = FILAMENT_EXTRUDER_OVERRIDE_KEYS.iter().any(|key| key.strip_prefix("filament_") == Some(opt_key.as_str()));
        let elem_index = if per_filament { self.current_extruder_id.get() } else { self.get_extruder_id() };
        match value.r#type() {
            ConfigOptionType::CoFloats => Ok(Data::Double(*element_at(vector::<f64>(value), elem_index))),
            ConfigOptionType::CoFloatsOrPercents => {
                let values = vector::<FloatOrPercent>(value);
                let idx = if values.len() == 1 { 0 } else { elem_index };
                let fop = element_at(values, idx);
                Ok(Data::Double(self.resolve_float_or_percent(src, opt.it_range, fop.value, fop.percent, Some(idx))?))
            }
            _ => Err(Self::throw_exception(not_a_scalar, opt.it_range)),
        }
    }

    /// OrcaSlicer 1024-1036 `void mark_deferred(expr &output) const`
    fn mark_deferred(&self, output: &mut Expr) {
        let Data::Str(s) = &output.data else {
            return;
        };
        output.deferred = match self.deferred_tags.into_iter().flatten().find(|tag| s.contains(tag.as_str())) {
            Some(tag) if s == tag => Deferred::Value,
            Some(_) => Deferred::Text,
            None => Deferred::None,
        };
    }

    /// 1080-1107 `static void vector_element_to_expr(const MyContext *ctx, OptWithPos &opt, expr &output)`:
    /// evaluating one element of a vector variable.
    fn vector_element_to_expr(&self, src: &[u8], opt: &OptWithPos<'_>, output: &mut Expr) -> TResult<()> {
        let value = self.get(&opt.opt);
        let vec = value.as_vector_base().expect("a vector option is a ConfigOptionVectorBase");
        // OrcaSlicer 1239-1241 looks for an empty vector before it looks for the index.
        if vec.empty() && (opt.has_index() || self.language == Language::Orca) {
            return Err(Self::throw_exception("Indexing an empty vector variable", opt.it_range));
        }
        if !opt.has_index() {
            output.data = self.vector_without_index_to_expr(src, opt, &*value)?;
            return Ok(());
        }
        let idx = if opt.index < 0 || opt.index as usize >= vec.size() { 0 } else { opt.index as usize };
        if vec.is_nil_at(idx) {
            return Err(Self::throw_exception("Trying to reference an undefined (nil) element of vector of optional values", opt.it_range));
        }
        output.data = match value.r#type() {
            ConfigOptionType::CoFloats | ConfigOptionType::CoPercents => Data::Double(vector::<f64>(&*value)[idx]),
            ConfigOptionType::CoInts | ConfigOptionType::CoEnums => Data::Int(vector::<i32>(&*value)[idx]),
            ConfigOptionType::CoStrings => Data::Str(vector::<String>(&*value)[idx].clone()),
            ConfigOptionType::CoPoints => {
                // Point.hpp:144 `to_string(const Vec2d &pt)`
                let p = &vector::<Vec2d>(&*value)[idx];
                let text = |v: f64| libslic3r::locales_utils::float_to_string_decimal_point(v, -1);
                Data::Str(format!("[{}, {}]", text(p.x), text(p.y)))
            }
            ConfigOptionType::CoBools => Data::Bool(vector::<u8>(&*value)[idx] != 0),
            // 1362-1370
            ConfigOptionType::CoFloatsOrPercents if self.language == Language::Orca => {
                let fop = &vector::<FloatOrPercent>(&*value)[idx];
                Data::Double(self.resolve_float_or_percent(src, opt.it_range, fop.value, fop.percent, Some(idx))?)
            }
            _ => return Err(Self::throw_exception("Unsupported vector variable type", opt.it_range)),
        };
        Ok(())
    }

    /// 1109-1112
    fn check_writable(opt: &OptWithPos<'_>) -> TResult<()> {
        if opt.writable {
            Ok(())
        } else {
            Err(Self::throw_exception("Cannot modify a read-only variable", opt.it_range))
        }
    }

    /// 1114-1117
    fn check_numeric(param: &Expr) -> TResult<()> {
        param.throw_if_not_numeric("Right side is not a numeric expression")
    }

    /// The value of a boolean right side: 1151-1153, 1191-1193, 1184-1186 and 1385-1387.
    fn check_bool(param: &Expr) -> TResult<bool> {
        match param.data {
            Data::Bool(b) => Ok(b),
            _ => Err(param.throw_exception("Right side is not a boolean expression")),
        }
    }

    /// 1119-1126
    fn evaluate_count(expr_count: &Expr) -> TResult<usize> {
        if !expr_count.is_int() {
            return Err(expr_count.throw_exception("Expected number of elements to fill a vector with."));
        }
        if expr_count.i() < 0 {
            return Err(expr_count.throw_exception("Negative number of elements specified."));
        }
        Ok(expr_count.i() as usize)
    }

    /// 1128-1158 `static void scalar_variable_assign_scalar(const MyContext *ctx, OptWithPos &lhs, const expr &rhs)`
    fn scalar_variable_assign_scalar(opt: &mut dyn ConfigOption, it_range: IteratorRange, rhs: &Expr) -> TResult<()> {
        match opt.r#type() {
            ConfigOptionType::CoFloat => {
                Self::check_numeric(rhs)?;
                scalar_mut::<ConfigOptionFloat>(opt).value = rhs.as_d();
            }
            ConfigOptionType::CoInt => {
                Self::check_numeric(rhs)?;
                scalar_mut::<ConfigOptionInt>(opt).value = rhs.as_i();
            }
            ConfigOptionType::CoString => scalar_mut::<ConfigOptionString>(opt).value = rhs.to_string(),
            ConfigOptionType::CoPercent => {
                Self::check_numeric(rhs)?;
                scalar_mut::<ConfigOptionPercent>(opt).value = rhs.as_d();
            }
            ConfigOptionType::CoBool => scalar_mut::<ConfigOptionBool>(opt).value = Self::check_bool(rhs)?,
            _ => return Err(Self::throw_exception("Unsupported output scalar variable type", it_range)),
        }
        Ok(())
    }

    /// 1160-1198 `static void vector_variable_element_assign_scalar(const MyContext *ctx, OptWithPos &lhs, const expr &rhs)`
    fn vector_variable_element_assign_scalar(&self, lhs: &OptWithPos<'_>, rhs: &Expr) -> TResult<()> {
        Self::check_writable(lhs)?;
        if !lhs.has_index() {
            return Err(Self::throw_exception("Referencing an output vector variable when scalar is expected", lhs.it_range));
        }
        self.with_mut(&lhs.opt, |opt| {
            let size = opt.as_vector_base().expect("a vector option is a ConfigOptionVectorBase").size();
            if size == 0 {
                return Err(Self::throw_exception("Indexing an empty vector variable", lhs.it_range));
            }
            if lhs.index >= size as i32 {
                return Err(Self::throw_exception("Index out of range", lhs.it_range));
            }
            let index = lhs.index as usize;
            match opt.r#type() {
                ConfigOptionType::CoFloats | ConfigOptionType::CoPercents => {
                    Self::check_numeric(rhs)?;
                    vector_mut::<f64>(opt)[index] = rhs.as_d();
                }
                ConfigOptionType::CoInts => {
                    Self::check_numeric(rhs)?;
                    vector_mut::<i32>(opt)[index] = rhs.as_i();
                }
                ConfigOptionType::CoStrings => vector_mut::<String>(opt)[index] = rhs.to_string(),
                ConfigOptionType::CoBools => vector_mut::<u8>(opt)[index] = Self::check_bool(rhs)? as u8,
                _ => return Err(Self::throw_exception("Unsupported output vector variable type", lhs.it_range)),
            }
            Ok(())
        })
    }

    /// 1168-1193 `static void vector_variable_assign_expr_with_count(const MyContext *ctx, OptWithPos &lhs, const
    /// expr &rhs_count, const expr &rhs_value)`
    fn vector_variable_assign_expr_with_count(&self, lhs: &OptPtr<'_>, rhs_count: &Expr, rhs_value: &Expr) -> TResult<()> {
        let count = Self::evaluate_count(rhs_count)?;
        self.with_mut(lhs, |opt| {
            match opt.r#type() {
                ConfigOptionType::CoFloats => {
                    Self::check_numeric(rhs_value)?;
                    *vector_mut::<f64>(opt) = vec![rhs_value.as_d(); count];
                }
                ConfigOptionType::CoInts => {
                    Self::check_numeric(rhs_value)?;
                    *vector_mut::<i32>(opt) = vec![rhs_value.as_i(); count];
                }
                ConfigOptionType::CoStrings => *vector_mut::<String>(opt) = vec![rhs_value.to_string(); count],
                ConfigOptionType::CoBools => *vector_mut::<u8>(opt) = vec![Self::check_bool(rhs_value)? as u8; count],
                // assert(false), compiled out: nothing is assigned.
                _ => {}
            }
            Ok(())
        })
    }

    /// 1195-1204 `static void variable_value(const MyContext *ctx, OptWithPos &opt, expr &output)`
    fn variable_value(&self, src: &[u8], opt: &OptWithPos<'_>, output: &mut Expr) -> TResult<()> {
        if !self.skipping() {
            if self.get(&opt.opt).is_vector() {
                self.vector_element_to_expr(src, opt, output)?;
            } else {
                self.scalar_variable_to_expr(src, opt, output)?;
            }
            self.mark_deferred(output);
        }
        output.it_range = opt.it_range;
        Ok(())
    }

    /// 1206-1223 `static void is_nil_test(const MyContext *ctx, OptWithPos &opt, expr &output)`: whether the scalar
    /// variable, or the element of a vector variable referenced by "opt[index]", is nullable and has a nil value.
    fn is_nil_test(&self, opt: &OptWithPos<'_>, output: &mut Expr) -> TResult<()> {
        if !self.skipping() {
            let value = self.get(&opt.opt);
            output.data = Data::Bool(if let Some(vec) = value.as_vector_base() {
                if !opt.has_index() {
                    return Err(Self::throw_exception("Referencing a vector variable when scalar is expected", opt.it_range));
                }
                if vec.empty() {
                    return Err(Self::throw_exception("Indexing an empty vector variable", opt.it_range));
                }
                vec.is_nil_at(if opt.index >= vec.size() as i32 { 0 } else { opt.index as usize })
            } else {
                value.is_nil()
            });
        }
        output.it_range = opt.it_range;
        Ok(())
    }

    /// 1231-1258 `static void new_old_variable(const MyContext *ctx, bool global_variable, const IteratorRange
    /// &it_range, NewOldVariable &out)`
    fn new_old_variable(&self, src: &[u8], global_variable: bool, it_range: IteratorRange) -> TResult<NewOldVariable<'static>> {
        let mut out = NewOldVariable { name: String::new(), it_range, opt: OptPtr::Null };
        if !self.skipping() {
            let key = range_string(src, it_range);
            if self.resolve_symbol(&key).is_some() {
                return Err(Self::throw_exception("Symbol is already defined in read-only system dictionary", it_range));
            }
            if self.config_outputs.as_ref().is_some_and(|c| c.borrow().option(&key).is_some()) {
                return Err(Self::throw_exception("Symbol is already defined as system output variable", it_range));
            }
            if global_variable {
                if self.global_config.is_none() {
                    return Err(Self::throw_exception("Global variables are not available in this context", it_range));
                }
                if self.has_local(&key) {
                    return Err(Self::throw_exception("Variable name already defined in local scope", it_range));
                }
                if self.has_global(&key) {
                    out.opt = OptPtr::Global(key.clone());
                }
            } else {
                if self.has_global(&key) {
                    return Err(Self::throw_exception("Variable name already defined in global scope", it_range));
                }
                if self.has_local(&key) {
                    out.opt = OptPtr::Local(key.clone());
                }
            }
            out.name = key;
        }
        Ok(out)
    }

    /// 1260-1270 `static void scalar_variable_assign_scalar_expression(const MyContext *ctx, OptWithPos &opt, const
    /// expr &param)`: decoding a scalar variable symbol "opt", assigning it a value of "param".
    fn scalar_variable_assign_scalar_expression(&self, opt: &OptWithPos<'_>, param: &Expr) -> TResult<()> {
        if !self.skipping() {
            Self::check_writable(opt)?;
            if self.get(&opt.opt).is_vector() {
                self.vector_variable_element_assign_scalar(opt, param)?;
            } else {
                self.with_mut(&opt.opt, |o| Self::scalar_variable_assign_scalar(o, opt.it_range, param))?;
            }
        }
        Ok(())
    }

    /// 1272-1295 `static void scalar_variable_new_from_scalar_expression(const MyContext *ctx, bool global_variable,
    /// NewOldVariable &lhs, const expr &rhs)`
    fn scalar_variable_new_from_scalar_expression(&self, global_variable: bool, lhs: &NewOldVariable<'_>, rhs: &Expr) -> TResult<()> {
        if self.skipping() {
        } else if !matches!(lhs.opt, OptPtr::Null) {
            if self.get(&lhs.opt).is_vector() {
                return Err(Self::throw_exception("Cannot assign a scalar value to a vector variable.", rhs.it_range));
            }
            self.with_mut(&lhs.opt, |o| Self::scalar_variable_assign_scalar(o, lhs.it_range, rhs))?;
        } else {
            let opt_new: Box<dyn ConfigOption> = match &rhs.data {
                Data::Bool(b) => Box::new(ConfigOptionBool::with_value(*b)),
                Data::Int(i) => Box::new(ConfigOptionInt::with_value(*i)),
                Data::Double(d) => Box::new(ConfigOptionFloat::with_value(*d)),
                Data::Str(s) => Box::new(ConfigOptionString::with_value(s.clone())),
                // assert(false): an expression that is not skipped has a value.
                Data::Empty => return Ok(()),
            };
            self.store_new_variable(&lhs.name, opt_new, global_variable);
        }
        Ok(())
    }

    /// 1297-1322 `static void vector_variable_new_from_array(const MyContext *ctx, bool global_variable,
    /// NewOldVariable &lhs, const expr &rhs_count, const expr &rhs_value)`
    fn vector_variable_new_from_array(&self, global_variable: bool, lhs: &NewOldVariable<'_>, rhs_count: &Expr, rhs_value: &Expr) -> TResult<()> {
        if self.skipping() {
        } else if !matches!(lhs.opt, OptPtr::Null) {
            if self.get(&lhs.opt).is_scalar() {
                return Err(Self::throw_exception("Cannot assign a vector value to a scalar variable.", rhs_value.it_range));
            }
            self.vector_variable_assign_expr_with_count(&lhs.opt, rhs_count, rhs_value)?;
        } else {
            let count = Self::evaluate_count(rhs_count)?;
            let opt_new: Box<dyn ConfigOption> = match &rhs_value.data {
                Data::Bool(b) => Box::new(ConfigOptionBools::from_values(vec![*b as u8; count])),
                Data::Int(i) => Box::new(ConfigOptionInts::from_values(vec![*i; count])),
                Data::Double(d) => Box::new(ConfigOptionFloats::from_values(vec![*d; count])),
                Data::Str(s) => Box::new(ConfigOptionStrings::from_values(vec![s.clone(); count])),
                // assert(false): an expression that is not skipped has a value.
                Data::Empty => return Ok(()),
            };
            self.store_new_variable(&lhs.name, opt_new, global_variable);
        }
        Ok(())
    }

    /// 1324-1336 `static void vector_variable_assign_array(const MyContext *ctx, OptWithPos &lhs, const expr
    /// &rhs_count, const expr &rhs_value)`
    fn vector_variable_assign_array(&self, lhs: &OptWithPos<'_>, rhs_count: &Expr, rhs_value: &Expr) -> TResult<()> {
        if !self.skipping() {
            Self::check_writable(lhs)?;
            if self.get(&lhs.opt).is_scalar() {
                return Err(Self::throw_exception("Cannot assign a vector value to a scalar variable.", rhs_value.it_range));
            }
            self.vector_variable_assign_expr_with_count(&lhs.opt, rhs_count, rhs_value)?;
        }
        Ok(())
    }

    /// 1347-1392 `static void vector_variable_assign_initializer_list(const MyContext *ctx, OptWithPos &lhs, const
    /// std::vector<expr> &il)`, with the option of `lhs`.
    fn vector_variable_assign_initializer_list(opt: &mut dyn ConfigOption, it_range: IteratorRange, il: &[Expr]) -> TResult<()> {
        if opt.is_scalar() {
            if let [value] = il {
                // scalar_var = ( scalar )
                Self::scalar_variable_assign_scalar(opt, it_range, value)?;
            } else {
                // scalar_var = ()
                // or
                // scalar_var = ( scalar, scalar, ... )
                return Err(Self::throw_exception("Cannot assign a vector value to a scalar variable.", it_range));
            }
        }
        match opt.r#type() {
            ConfigOptionType::CoFloats => {
                il.iter().try_for_each(Self::check_numeric)?;
                *vector_mut::<f64>(opt) = il.iter().map(Expr::as_d).collect();
            }
            ConfigOptionType::CoInts => {
                il.iter().try_for_each(Self::check_numeric)?;
                *vector_mut::<i32>(opt) = il.iter().map(Expr::as_i).collect();
            }
            ConfigOptionType::CoStrings => *vector_mut::<String>(opt) = il.iter().map(Expr::to_string).collect(),
            ConfigOptionType::CoBools => {
                let values = il.iter().map(|i| Self::check_bool(i).map(u8::from)).collect::<TResult<Vec<u8>>>()?;
                *vector_mut::<u8>(opt) = values;
            }
            // assert(false), compiled out: nothing is assigned.
            _ => {}
        }
        Ok(())
    }

    /// 1394-1443 `static void vector_variable_new_from_initializer_list(const MyContext *ctx, bool global_variable,
    /// NewOldVariable &lhs, const std::vector<expr> &il)`
    fn vector_variable_new_from_initializer_list(&self, global_variable: bool, lhs: &NewOldVariable<'_>, il: &[Expr]) -> TResult<()> {
        if self.skipping() {
            return Ok(());
        }
        if !matches!(lhs.opt, OptPtr::Null) {
            // Assign to an existing vector variable.
            return self.with_mut(&lhs.opt, |opt| Self::vector_variable_assign_initializer_list(opt, lhs.it_range, il));
        }
        let (Some(front), Some(back)) = (il.first(), il.last()) else {
            return Err(Self::throw_exception(
                "Cannot create vector variable from an empty initializer list, because its type cannot be deduced.",
                lhs.it_range,
            ));
        };
        // Allocate a new vector variable.
        // First guesstimate type of the output vector.
        let mut opt_new: Box<dyn ConfigOption> = if il.iter().any(|i| matches!(i.data, Data::Str(_))) {
            // Convert everything to strings.
            Box::new(ConfigOptionStrings::from_values(Vec::new()))
        } else if il.iter().any(|i| matches!(i.data, Data::Bool(_))) {
            if il.iter().any(Expr::numeric_type) {
                return Err(Self::throw_exception(
                    "Right side is not valid: Mixing numeric and boolean types.",
                    (front.it_range.0, back.it_range.1),
                ));
            }
            Box::new(ConfigOptionBools::from_values(Vec::new()))
        } else if !il.iter().any(Expr::is_double) {
            // Output is numeric.
            Box::new(ConfigOptionInts::from_values(Vec::new()))
        } else {
            Box::new(ConfigOptionFloats::from_values(Vec::new()))
        };
        Self::vector_variable_assign_initializer_list(&mut *opt_new, lhs.it_range, il)?;
        self.store_new_variable(&lhs.name, opt_new, global_variable);
        Ok(())
    }

    /// 1445-1447
    fn is_vector_variable_reference(&self, var: &OptWithPos<'_>) -> bool {
        !matches!(var.opt, OptPtr::Null) && !var.has_index() && self.get(&var.opt).is_vector()
    }

    /// 1454-1481 `static void copy_vector_variable_to_vector_variable(const MyContext *ctx, OptWithPos &lhs, const
    /// OptWithPos &rhs)`
    fn copy_vector_variable_to_vector_variable(&self, lhs: &OptWithPos<'_>, rhs: &OptWithPos<'_>) -> TResult<()> {
        if self.skipping() {
            return Ok(());
        }
        Self::check_writable(lhs)?;
        let rhs_opt = ConfigOption::clone(&*self.get(&rhs.opt));
        if rhs.has_index() || !rhs_opt.is_vector() {
            return Err(Self::throw_exception("Cannot assign scalar to a vector", lhs.it_range));
        }
        if rhs_opt.is_nil() {
            return Err(Self::throw_exception(
                "Some elements of the right hand side vector variable of optional values are undefined (nil)",
                rhs.it_range,
            ));
        }
        self.with_mut(&lhs.opt, |opt| {
            if opt.r#type() != rhs_opt.r#type() {
                // Vector types are not compatible.
                let message = match opt.r#type() {
                    ConfigOptionType::CoFloats => "Left hand side is a float vector, while the right hand side is not.",
                    ConfigOptionType::CoInts => "Left hand side is an int vector, while the right hand side is not.",
                    ConfigOptionType::CoStrings => "Left hand side is a string vector, while the right hand side is not.",
                    ConfigOptionType::CoBools => "Left hand side is a bool vector, while the right hand side is not.",
                    _ => "Left hand side / right hand side vectors are not compatible.",
                };
                return Err(Self::throw_exception(message, lhs.it_range));
            }
            opt.set(&*rhs_opt).map_err(cfg_err)
        })
    }

    /// OrcaSlicer 1755-1758 `static bool could_be_vector_variable_reference(const NewOldVariable &var)`
    fn could_be_vector_variable_reference(&self, var: &NewOldVariable<'_>) -> bool {
        matches!(var.opt, OptPtr::Null) || self.get(&var.opt).is_vector()
    }

    /// OrcaSlicer 1788-1823 `static bool vector_variable_new_from_copy(const MyContext *ctx, bool global_variable,
    /// NewOldVariable &lhs, const OptWithPos &rhs)`: false lets the other rules resolve this case.
    fn vector_variable_new_from_copy(&self, global_variable: bool, lhs: &NewOldVariable<'_>, rhs: &OptWithPos<'_>) -> TResult<bool> {
        if self.skipping() {
            return Ok(false);
        }
        if !matches!(lhs.opt, OptPtr::Null) {
            let lhs_opt = OptWithPos { opt: lhs.opt.clone(), writable: true, index: -1, it_range: lhs.it_range };
            self.copy_vector_variable_to_vector_variable(&lhs_opt, rhs)?;
            return Ok(true);
        }
        let opt_new: Box<dyn ConfigOption> = {
            let rhs_opt = self.get(&rhs.opt);
            if rhs.has_index() || !rhs_opt.is_vector() {
                return Ok(false);
            }
            if rhs_opt.is_nil() {
                return Err(Self::throw_exception(
                    "Some elements of the right hand side vector variable of optional values are undefined (nil)",
                    rhs.it_range,
                ));
            }
            // Clone the vector variable.
            match rhs_opt.r#type() {
                ConfigOptionType::CoFloats | ConfigOptionType::CoInts | ConfigOptionType::CoStrings | ConfigOptionType::CoBools => {
                    ConfigOption::clone(&*rhs_opt)
                }
                ConfigOptionType::CoPercents => Box::new(ConfigOptionFloats::from_values(vector::<f64>(&*rhs_opt).clone())),
                _ => return Err(Self::throw_exception("Duplicating this type of vector variable is not supported", rhs.it_range)),
            }
        };
        self.store_new_variable(&lhs.name, opt_new, global_variable);
        Ok(true)
    }

    /// OrcaSlicer 1871-1880 `static void filament_change(const MyContext* ctx, expr& param)`
    fn filament_change(&self, param: &Expr) -> TResult<()> {
        if param.is_empty() {
            // Inside an if / else block to be skipped
            return Ok(());
        }
        param.throw_if_deferred()?;
        // FIDELITY-NOTE: `as_i()` of a value that is not a number reads the wrong member of the union; it is 0 here.
        self.current_extruder_id.set(param.as_i() as usize);
        Ok(())
    }

    /// 1524-1542 `is_vector_empty` and `vector_size`: the size of a vector variable.
    fn vector_size(&self, opt: &OptWithPos<'_>, function: &str) -> TResult<usize> {
        let value = self.get(&opt.opt);
        match value.as_vector_base() {
            Some(vec) if !opt.has_index() => Ok(vec.size()),
            _ => Err(Self::throw_exception(&format!("parameter of {function}() is not a vector variable"), opt.it_range)),
        }
    }

    /// 1544-1553 `static void evaluate_index(expr &expr_index, int &output)`: verify that the expression returns an
    /// integer, which may be used to address a vector.
    fn evaluate_index(expr_index: &Expr, output: &mut i32) -> TResult<()> {
        if !expr_index.is_empty() {
            if !expr_index.is_int() {
                return Err(expr_index.throw_exception("Non-integer index is not allowed to address a vector variable."));
            }
            *output = expr_index.i();
        }
        Ok(())
    }

    /// 1555-1564 `static void random(const MyContext *ctx, expr &param1, expr &param2)`
    fn random(&self, param1: &mut Expr, param2: &Expr) -> TResult<()> {
        if self.skipping() {
            return Ok(());
        }
        match &self.context_data {
            None => Err(Self::throw_exception("Random number generator not available in this context.", (param1.it_range.0, param2.it_range.1))),
            Some(context_data) => Expr::random(param1, param2, &mut context_data.borrow_mut().rng),
        }
    }

    /// 1566-1571 `static void throw_exception(const std::string &msg, const IteratorRange &it_range)`
    fn throw_exception(msg: &str, it_range: IteratorRange) -> Throw {
        // An asterix is added to the start of the string to differentiate the boost::spirit::info::tag content
        // between the grammer terminal / non-terminal symbol name and a free-form error message.
        expectation_failure(it_range.0, it_range.1, &format!("*{msg}"))
    }

    /// 1573-1618 `static void process_error_message(const MyContext *context, const boost::spirit::info &info, const
    /// Iterator &it_begin, const Iterator &it_end, const Iterator &it_error)`
    fn process_error_message(&self, info_tag: &str, src: &[u8], it_error: usize) -> TResult<()> {
        if it_error > src.len() {
            // std::string(it_begin, it_error) or std::string(it_error, it_end): a range of negative length.
            return Err(length_error());
        }
        let mut msg = self.error_message.borrow_mut();
        let (first, last) = src.split_at(it_error);
        let first_pos = first.iter().rposition(|&c| c == b'\n').map_or(0, |at| at + 1);
        let last_pos = last.iter().position(|&c| c == b'\n').unwrap_or(last.len());
        // Calculate the current line number.
        let line_nr = 1 + first.iter().filter(|&&c| c == b'\n').count();
        let error_line = &src[first_pos..it_error + last_pos];
        // Position of the it_error from the start of its line.
        let error_pos = it_error - first_pos;
        msg.push_str(&format!("Parsing error at line {line_nr}"));
        if let Some(text) = info_tag.strip_prefix('*') {
            // The gat contains an explanatory string.
            msg.push_str(": ");
            msg.push_str(text);
        } else if let Some(text) = tag_to_error_message(info_tag, self.language) {
            // Use the human readable error message.
            msg.push_str(". ");
            msg.push_str(text);
        } else {
            // A generic error report based on the nonterminal or terminal symbol name.
            msg.push_str(". Expecting tag ");
            msg.push_str(info_tag);
        }
        msg.push('\n');
        // This hack removes all non-UTF8 characters from the source line, so that the upstream wxWidgets conversions
        // from UTF8 to UTF16 don't bail out.
        msg.push_str(&nowide_narrow_widen(error_line));
        msg.push('\n');
        msg.push_str(&" ".repeat(error_pos));
        msg.push_str("^\n");
        Ok(())
    }
}

// ---- client::InterpolateTableContext, 1625-1687 ----

/// 1626-1630 `struct Item`
struct TableItem {
    x: f64,
    it_range_x: IteratorRange,
    y: f64,
}

/// libslic3r.h:302-307 `lerp(const T& a, const T& b, Number t)`
fn lerp(a: f64, b: f64, t: f64) -> f64 {
    // `(Number(1) - t) * a + t * b`, one contracted expression.
    (1.0 - t).mul_add(a, t * b)
}

/// 1648-1686 `static void evaluate(const expr &expr_x, const InterpolateTableContext &table, expr &out)`
fn interpolate_table_evaluate(expr_x: &Expr, table: &[TableItem], out: &mut Expr, language: Language) -> TResult<()> {
    const EPSILON: f64 = 1e-4;
    if expr_x.is_empty() {
        return Ok(());
    }
    // Check whether the table X values are sorted.
    let x = expr_x.as_d();
    let mut evaluated = false;
    for pair in table.windows(2) {
        let (x0, x1) = (pair[0].x, pair[1].x);
        if x0 > x1 {
            // Without an asterisk the message is taken for the name of a grammar rule.
            let message = match language {
                Language::Snapmaker => "X coordinates of the table must be increasing",
                Language::Orca => "*X coordinates of the table must be increasing",
            };
            return Err(expectation_failure(pair[0].it_range_x.0, pair[1].it_range_x.1, message));
        }
        if !evaluated && x >= x0 && x <= x1 {
            let (y0, y1) = (pair[0].y, pair[1].y);
            out.data = Data::Double(if x == x0 {
                y0
            } else if x == x1 {
                y1
            } else if (x0 - x1).abs() < EPSILON {
                0.5 * (y0 + y1)
            } else {
                lerp(y0, y1, (x - x0) / (x1 - x0))
            });
            evaluated = true;
        }
    }
    if !evaluated {
        // Clamp x into the table range with EPSILON.
        // FIDELITY-NOTE: the C++ reads the first item of an empty table, which crashes; here the value is outside it.
        let outside = || expr_x.throw_exception("Interpolation value is outside the table range");
        let (front, back) = (table.first().ok_or_else(outside)?, table.last().ok_or_else(outside)?);
        if x > front.x - EPSILON && x < front.x {
            out.data = Data::Double(front.y);
        } else if x > back.x && x < back.x + EPSILON {
            out.data = Data::Double(back.y);
        } else {
            // The value is really outside the table range.
            return Err(outside());
        }
    }
    Ok(())
}

// ---- client::macro_processor, 1926-2337 ----

/// 2223-2248 `keywords`
const KEYWORDS: [&str; 25] = [
    "and", "digits", "zdigits", "empty", "if", "int", "is_nil", "local", "else", "elsif", "endif", "false", "global", "interpolate_table", "min", "max",
    "random", "repeat", "round", "not", "one_of", "or", "size", "true", //("inf")
    "\0",
];

/// OrcaSlicer 2572-2577: the keywords it adds.
const KEYWORDS_ORCA: [&str; 4] = ["regex_replace", "filament_change", "floor", "ceil"];

/// 1926-2337 `struct macro_processor : qi::grammar<Iterator, std::string(const MyContext*), qi::locals<bool>, skipper>`:
/// one method for each rule, handed its iterator as `first`. `Ok(None)` is a rule that does not match.
struct MacroProcessor<'s, 'c, 'a> {
    src: &'s [u8],
    ctx: &'c MyContext<'a>,
}

impl<'c> MacroProcessor<'_, 'c, '_> {
    // Qi primitives

    /// 1804-1825 `ascii_char_skipper_parser::parse`
    fn skipper(&self, first: &mut usize) -> TResult<bool> {
        let mut it = *first;
        // Let the UTF-8 parser throw if it encounters an invalid UTF-8 sequence.
        if !Utf8CharSkipperParser::parse(self.src, &mut it)? {
            return Ok(false);
        }
        let c = self.src[*first];
        if it - *first > 1 || c >= 0x80 {
            return Err(MyContext::throw_exception(
                "Non-ASCII7 characters are only allowed inside text blocks and string literals, not inside code blocks.",
                (*first, it),
            ));
        }
        if matches!(c, b'\r' | b'\n' | b'\t' | b' ') {
            // Skip the whitespaces
            *first += 1;
            Ok(true)
        } else {
            // Stop skipping, let this 7bit ASCII character be processed.
            Ok(false)
        }
    }

    /// `qi::skip_over(first, last, skipper)`
    fn skip_over(&self, first: &mut usize) -> TResult<()> {
        while self.skipper(first)? {}
        Ok(())
    }

    /// `lit("str")`: pre-skip, then match the whole string or nothing.
    fn lit(&self, first: &mut usize, s: &str) -> TResult<bool> {
        self.skip_over(first)?;
        let found = self.src[*first..].starts_with(s.as_bytes());
        if found {
            *first += s.len();
        }
        Ok(found)
    }

    /// `> lit(ch)`
    fn expect_char(&self, first: &mut usize, ch: &str) -> TResult<()> {
        if self.lit(first, ch)? {
            Ok(())
        } else {
            Err(expectation_failure(*first, *first, "literal-char"))
        }
    }

    /// `> rule(_r1)`: `what` is the name of the rule.
    fn expect<T>(&self, first: &mut usize, what: &str, rule: impl Fn(&Self, &mut usize) -> PResult<T>) -> TResult<T> {
        match rule(self, first)? {
            Some(value) => Ok(value),
            None => Err(expectation_failure(*first, *first, what)),
        }
    }

    /// The tail of `kw = distinct(qi::copy(alnum | '_'))`, parsed without a skipper.
    fn distinct_tail(&self, at: usize) -> bool {
        self.src.get(at).is_some_and(|&c| is_alnum(c) || c == b'_')
    }

    /// `kw["str"]`
    fn kw(&self, first: &mut usize, s: &str) -> TResult<bool> {
        let mut iter = *first;
        if !self.lit(&mut iter, s)? || self.distinct_tail(iter) {
            return Ok(false);
        }
        *first = iter;
        Ok(true)
    }

    /// `kw[keywords]`: the longest keyword at the iterator, as a whole word.
    fn kw_keywords(&self, first: usize) -> TResult<bool> {
        let mut iter = first;
        self.skip_over(&mut iter)?;
        let added: &[&str] = if self.ctx.language == Language::Orca { &KEYWORDS_ORCA } else { &[] };
        let longest = KEYWORDS.iter().chain(added).filter(|k| self.src[iter..].starts_with(k.as_bytes())).map(|k| k.len()).max();
        Ok(longest.is_some_and(|n| !self.distinct_tail(iter + n)))
    }

    /// `eoi`
    fn eoi(&self, first: &mut usize) -> TResult<bool> {
        self.skip_over(first)?;
        Ok(*first == self.src.len())
    }

    /// `iter_pos`
    fn iter_pos(&self, first: &mut usize) -> TResult<usize> {
        self.skip_over(first)?;
        Ok(*first)
    }

    /// `+lit(';')`
    fn semicolons(&self, first: &mut usize) -> TResult<bool> {
        let mut it = *first;
        if !self.lit(&mut it, ";")? {
            return Ok(false);
        }
        while self.lit(&mut it, ";")? {}
        *first = it;
        Ok(true)
    }

    // Rules

    /// 1965-1970 `start`
    fn start(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        // (eps(px::bind(&MyContext::evaluate_full_macro, _r1)) > text_block(_r1) [_val=_1])
        self.skip_over(&mut iter)?;
        let val = if !self.ctx.just_boolean_expression {
            self.text_block(&mut iter)?
        } else {
            // | conditional_expression(_r1) [ px::bind(&expr::evaluate_boolean_to_string, _1, _val) ]
            match self.conditional_expression(&mut iter)? {
                Some(e) => e.evaluate_boolean_to_string()?,
                None => return Ok(None),
            }
        };
        // > eoi
        if !self.eoi(&mut iter)? {
            return Err(expectation_failure(iter, iter, "eoi"));
        }
        *first = iter;
        Ok(Some(val))
    }

    /// 1972-1980 `text_block`
    fn text_block(&self, first: &mut usize) -> TResult<String> {
        let mut iter = *first;
        let mut val = String::new();
        loop {
            // text [_val+=_1]
            if let Some(text) = self.text(&mut iter)? {
                val += &text;
                continue;
            }
            // Allow back tracking after '{' in case of a text_block embedded inside a condition.
            // In that case the inner-most {else} wins and the {if}/{elsif}/{else} shall be paired.
            // {elsif}/{else} without an {if} will be allowed to back track from the embedded text_block.
            // | (lit('{') >> (macros(_r1)[_val += _1] > '}') | '}'): a text never ends before a '}', so the second
            // alternative is not reached.
            let mut it = iter;
            if self.lit(&mut it, "{")? {
                if let Some(text) = self.macros(&mut it)? {
                    val += &text;
                    self.expect_char(&mut it, "}")?;
                    iter = it;
                    continue;
                }
            }
            // | (lit('[') > legacy_variable_expansion(_r1) [_val+=_1] > ']')
            let mut it = iter;
            if self.lit(&mut it, "[")? {
                val += &self.expect(&mut it, "legacy_variable_expansion", Self::legacy_variable_expansion)?;
                self.expect_char(&mut it, "]")?;
                iter = it;
                continue;
            }
            break;
        }
        *first = iter;
        Ok(val)
    }

    /// 1984 `text`: free-form text up to a first brace, including spaces and newlines. The free-form text will be
    /// inserted into the processed text without a modification.
    fn text(&self, first: &mut usize) -> PResult<String> {
        let begin = *first;
        while self.src.get(*first).is_some_and(|&c| c != b'[' && c != b'{') {
            Utf8CharSkipperParser::parse(self.src, first)?;
        }
        Ok((*first != begin).then(|| range_string(self.src, (begin, *first))))
    }

    /// One pass of the loops of 1990, 1994 and 1996: `block(_r1)[_val += _1] | (statement(_r1) > (+lit(';') |
    /// &end))[_val += _1] | +lit(';')`, where `end` are the words that may follow a statement without a semicolon.
    fn macro_item(&self, iter: &mut usize, val: &mut String, end: &[&str]) -> TResult<bool> {
        if let Some(text) = self.block(iter)? {
            *val += &text;
            return Ok(true);
        }
        let mut it = *iter;
        if let Some(text) = self.statement(&mut it)? {
            if !self.semicolons(&mut it)? {
                let mut ends = false;
                for word in end {
                    let mut probe = it;
                    ends = ends || if *word == "}" { self.lit(&mut probe, word)? } else { self.kw(&mut probe, word)? };
                }
                if !ends {
                    return Err(expectation_failure(it, it, "alternative"));
                }
            }
            *val += &text;
            *iter = it;
            return Ok(true);
        }
        self.semicolons(iter)
    }

    /// 1989-1991 `macros`: new style of macro expansion. The macro expansion may contain numeric or string
    /// expressions, ifs and cases.
    fn macros(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        let mut val = String::new();
        if !self.macro_item(&mut iter, &mut val, &["}"])? {
            return Ok(None);
        }
        while self.macro_item(&mut iter, &mut val, &["}"])? {}
        *first = iter;
        Ok(Some(val))
    }

    /// 1994 `if_macros`. if_macros and else_macros only differ by the look-ahead ending condition, which is to not
    /// have to repeat the last semicolon at the end of the block.
    fn if_macros(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        if !self.kw(&mut iter, "then")? {
            return Ok(None);
        }
        let mut val = String::new();
        while self.macro_item(&mut iter, &mut val, &["elsif", "else", "endif"])? {}
        *first = iter;
        Ok(Some(val))
    }

    /// 1996 `else_macros`
    fn else_macros(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        let mut val = String::new();
        while self.macro_item(&mut iter, &mut val, &["endif"])? {}
        *first = iter;
        Ok(Some(val))
    }

    /// 2000-2004 `block`: blocks do not require a separating semicolon.
    fn block(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        if !self.kw(&mut iter, "if")? {
            return Ok(None);
        }
        let val = self.expect(&mut iter, "if_else_output", Self::if_else_output)?;
        *first = iter;
        Ok(Some(val))
    }

    /// 2007-2011 `statement`: statements require a separating semicolon.
    fn statement(&self, first: &mut usize) -> PResult<String> {
        if self.assignment_statement(first)?.is_some() || self.new_variable_statement(first)?.is_some() {
            return Ok(Some(String::new()));
        }
        Ok(self.conditional_expression(first)?.map(|e| e.to_string2()))
    }

    /// 2015-2024 `if_else_output`: an if expression enclosed in {} (the outmost {} are already parsed by the caller).
    /// Also }{ could be replaced with ; to simplify writing of pure code.
    fn if_else_output(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        let mut val = String::new();
        // eps[_a=true]
        self.skip_over(&mut iter)?;
        let mut a = true;
        // (bool_expr_eval(_r1)[block_enter(_r1, _1)] > (if_text_block(_r1) | if_macros(_r1))) [block_exit(_r1, _1, _a, _2, _val)]
        {
            let mut it = iter;
            let Some(condition) = self.bool_expr_eval(&mut it)? else {
                return Err(expectation_failure(iter, iter, "expect_operator"));
            };
            self.ctx.block_enter(condition);
            let text = self.if_body(&mut it, Self::if_macros)?;
            self.ctx.block_exit(condition, &mut a, text, &mut val);
            iter = it;
        }
        // *((kw["elsif"] > bool_expr_eval(_r1)[block_enter(_r1, _1 && _a)] > (if_text_block(_r1) | if_macros(_r1)))
        //     [block_exit(_r1, _1, _a, _2, _val)])
        loop {
            let mut it = iter;
            if !self.kw(&mut it, "elsif")? {
                break;
            }
            let condition = self.expect(&mut it, "bool_expr_eval", Self::bool_expr_eval)?;
            self.ctx.block_enter(condition && a);
            let text = self.if_body(&mut it, Self::if_macros)?;
            self.ctx.block_exit(condition, &mut a, text, &mut val);
            iter = it;
        }
        // -(kw["else"] > eps[block_enter(_r1, _a)] > (if_text_block(_r1) | else_macros(_r1))) [block_exit(_r1, _a, _a, _1, _val)]
        {
            let mut it = iter;
            if self.kw(&mut it, "else")? {
                self.skip_over(&mut it)?;
                self.ctx.block_enter(a);
                let text = self.if_body(&mut it, Self::else_macros)?;
                self.ctx.block_exit(a, &mut a, text, &mut val);
                iter = it;
            }
        }
        // kw["endif"]
        if !self.kw(&mut iter, "endif")? {
            return Err(expectation_failure(iter, iter, "distinct"));
        }
        *first = iter;
        Ok(Some(val))
    }

    /// `> (if_text_block(_r1) | if_macros(_r1))`, `> (if_text_block(_r1) | else_macros(_r1))`
    fn if_body(&self, it: &mut usize, macros: fn(&Self, &mut usize) -> PResult<String>) -> TResult<String> {
        if let Some(text) = self.if_text_block(it)? {
            return Ok(text);
        }
        match macros(self, it)? {
            Some(text) => Ok(text),
            None => Err(expectation_failure(*it, *it, "alternative")),
        }
    }

    /// 2025 `if_text_block = (lit('}') > text_block(_r1) > '{')`
    fn if_text_block(&self, first: &mut usize) -> PResult<String> {
        let mut iter = *first;
        if !self.lit(&mut iter, "}")? {
            return Ok(None);
        }
        let val = self.text_block(&mut iter)?;
        self.expect_char(&mut iter, "{")?;
        *first = iter;
        Ok(Some(val))
    }

    /// 2039-2045 `legacy_variable_expansion`: legacy variable expansion of the original Slic3r, in the form of
    /// [scalar_variable] or [vector_variable_index].
    fn legacy_variable_expansion(&self, first: &mut usize) -> PResult<String> {
        let mut it = *first;
        let Some(id) = self.identifier(&mut it)? else {
            return Ok(None);
        };
        // (identifier >> &lit(']'))
        let mut probe = it;
        if self.lit(&mut probe, "]")? {
            let val = self.ctx.legacy_variable_expansion(self.src, id)?;
            *first = it;
            return Ok(Some(val));
        }
        // | (identifier > lit('[') > identifier > ']')
        self.expect_char(&mut it, "[")?;
        let index = self.expect(&mut it, "identifier", Self::identifier)?;
        self.expect_char(&mut it, "]")?;
        let val = self.ctx.legacy_variable_expansion2(self.src, id, index)?;
        *first = it;
        Ok(Some(val))
    }

    /// 2047-2050 `identifier = ! kw[keywords] >> raw[lexeme[(alpha | '_') >> *(alnum | '_')]]`
    fn identifier(&self, first: &mut usize) -> PResult<IteratorRange> {
        if self.kw_keywords(*first)? {
            return Ok(None);
        }
        let mut iter = *first;
        self.skip_over(&mut iter)?;
        let begin = iter;
        if !self.src.get(iter).is_some_and(|&c| is_alpha(c) || c == b'_') {
            return Ok(None);
        }
        while self.distinct_tail(iter) {
            iter += 1;
        }
        *first = iter;
        Ok(Some((begin, iter)))
    }

    /// 2052-2058 `conditional_expression`
    fn conditional_expression(&self, first: &mut usize) -> PResult<Expr> {
        let mut iter = *first;
        // logical_or_expression(_r1) [_val = _1]
        let Some(mut val) = self.logical_or_expression(&mut iter)? else {
            return Ok(None);
        };
        // >> -('?' > eps[evaluate_boolean(_val, _a)] > eps[block_enter(_r1, _a)] > conditional_expression(_r1)[block_exit_ternary(_r1, _a, _1, _val)]
        //      > ':' > eps[block_enter(_r1, ! _a)] > conditional_expression(_r1)[block_exit_ternary(_r1, ! _a, _1, _val)])
        let mut it = iter;
        if self.lit(&mut it, "?")? {
            let mut a = false;
            self.skip_over(&mut it)?;
            val.evaluate_boolean(&mut a)?;
            self.ctx.block_enter(a);
            let value = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
            self.ctx.block_exit_ternary(a, value, &mut val);
            self.expect_char(&mut it, ":")?;
            self.skip_over(&mut it)?;
            self.ctx.block_enter(!a);
            let value = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
            self.ctx.block_exit_ternary(!a, value, &mut val);
            iter = it;
        }
        *first = iter;
        Ok(Some(val))
    }

    /// `operand(_r1)[_val = _1] >> *((op > operand(_r1))[action(_val, _1)] | ...)`: the operators of a level are tried in
    /// order. An operator of letters is a word of its own.
    fn binary(
        &self,
        first: &mut usize,
        operand: fn(&Self, &mut usize) -> PResult<Expr>,
        what: &str,
        operators: &[(&str, &dyn Fn(&mut Expr, &Expr) -> TResult<()>)],
    ) -> PResult<Expr> {
        let mut iter = *first;
        let Some(mut val) = operand(self, &mut iter)? else {
            return Ok(None);
        };
        'operators: loop {
            for (op, action) in operators {
                let mut it = iter;
                let found = if op.as_bytes()[0].is_ascii_alphabetic() { self.kw(&mut it, op)? } else { self.lit(&mut it, op)? };
                if found {
                    let rhs = self.expect(&mut it, what, operand)?;
                    action(&mut val, &rhs)?;
                    iter = it;
                    continue 'operators;
                }
            }
            break;
        }
        *first = iter;
        Ok(Some(val))
    }

    /// 2060-2063 `logical_or_expression`
    fn logical_or_expression(&self, first: &mut usize) -> PResult<Expr> {
        let or = |lhs: &mut Expr, rhs: &Expr| Expr::logical_op(lhs, rhs, '|', self.ctx.language);
        self.binary(first, Self::logical_and_expression, "logical_and_expression", &[("or", &or), ("||", &or)])
    }

    /// 2065-2068 `logical_and_expression`
    fn logical_and_expression(&self, first: &mut usize) -> PResult<Expr> {
        let and = |lhs: &mut Expr, rhs: &Expr| Expr::logical_op(lhs, rhs, '&', self.ctx.language);
        // 2078 equality_expression.name("bool expression")
        self.binary(first, Self::equality_expression, "bool expression", &[("and", &and), ("&&", &and)])
    }

    /// 2070-2078 `equality_expression`
    fn equality_expression(&self, first: &mut usize) -> PResult<Expr> {
        let mut iter = *first;
        let Some(mut val) = self.relational_expression(&mut iter)? else {
            return Ok(None);
        };
        'operators: loop {
            for (op, invert) in [("==", false), ("!=", true), ("<>", true)] {
                let mut it = iter;
                if self.lit(&mut it, op)? {
                    let rhs = self.expect(&mut it, "relational_expression", Self::relational_expression)?;
                    Expr::compare_op(&mut val, &rhs, '=', invert)?;
                    iter = it;
                    continue 'operators;
                }
            }
            for (op, regex_op) in [("=~", '='), ("!~", '!')] {
                let mut it = iter;
                if self.lit(&mut it, op)? {
                    let rhs = self.expect(&mut it, "regular_expression", Self::regular_expression)?;
                    Expr::regex_assign(&mut val, self.src, rhs, regex_op)?;
                    iter = it;
                    continue 'operators;
                }
            }
            break;
        }
        *first = iter;
        Ok(Some(val))
    }

    /// 2082 `bool_expr_eval`: evaluate a boolean expression stored as expr into a boolean value. Throw if the
    /// equality_expression does not produce a expr of boolean type.
    fn bool_expr_eval(&self, first: &mut usize) -> PResult<bool> {
        let Some(e) = self.conditional_expression(first)? else {
            return Ok(None);
        };
        let mut val = false;
        e.evaluate_boolean(&mut val)?;
        Ok(Some(val))
    }

    /// 2085-2092 `relational_expression`
    fn relational_expression(&self, first: &mut usize) -> PResult<Expr> {
        self.binary(
            first,
            Self::additive_expression,
            "additive_expression",
            &[
                ("<=", &|lhs, rhs| Expr::compare_op(lhs, rhs, '>', true)),
                (">=", &|lhs, rhs| Expr::compare_op(lhs, rhs, '<', true)),
                ("<", &|lhs, rhs| Expr::compare_op(lhs, rhs, '<', false)),
                (">", &|lhs, rhs| Expr::compare_op(lhs, rhs, '>', false)),
            ],
        )
    }

    /// 2094-2099 `additive_expression`
    fn additive_expression(&self, first: &mut usize) -> PResult<Expr> {
        let operators: &[(&str, &dyn Fn(&mut Expr, &Expr) -> TResult<()>)] = &[("+", &Expr::add_assign), ("-", &Expr::sub_assign)];
        self.binary(first, Self::multiplicative_expression, "multiplicative_expression", operators)
    }

    /// 2101-2107 `multiplicative_expression`
    fn multiplicative_expression(&self, first: &mut usize) -> PResult<Expr> {
        let operators: &[(&str, &dyn Fn(&mut Expr, &Expr) -> TResult<()>)] = &[("*", &Expr::mul_assign), ("/", &Expr::div_assign), ("%", &Expr::rem_assign)];
        self.binary(first, Self::unary_expression, "unary_expression", operators)
    }

    /// 2109-2122 `assignment_statement`
    fn assignment_statement(&self, first: &mut usize) -> PResult<()> {
        let mut iter = *first;
        // (variable_reference(_r1)[_a = _1] >> '=')
        let Some(a) = self.variable_reference(&mut iter)? else {
            return Ok(None);
        };
        if !self.lit(&mut iter, "=")? {
            return Ok(None);
        }
        // Consumes also '(' conditional_expression ')', that means enclosing an expression into braces makes it a single value vector initializer.
        if let Some(il) = self.initializer_list(&mut iter)? {
            if !self.ctx.skipping() {
                MyContext::check_writable(&a)?;
                self.ctx.with_mut(&a.opt, |opt| MyContext::vector_variable_assign_initializer_list(opt, a.it_range, &il))?;
            }
            *first = iter;
            return Ok(Some(()));
        }
        // Process it before conditional_expression, as conditional_expression requires a vector reference to be augmented with an index.
        // Only process such variable references, which return a naked vector variable.
        {
            let mut it = iter;
            self.skip_over(&mut it)?;
            if self.ctx.is_vector_variable_reference(&a) {
                if let Some(rhs) = self.variable_reference(&mut it)? {
                    self.ctx.copy_vector_variable_to_vector_variable(&a, &rhs)?;
                    *first = it;
                    return Ok(Some(()));
                }
            }
        }
        // Would NOT consume '(' conditional_expression ')' because such value was consumed with the expression above.
        if let Some(value) = self.conditional_expression(&mut iter)? {
            self.ctx.scalar_variable_assign_scalar_expression(&a, &value)?;
            *first = iter;
            return Ok(Some(()));
        }
        if let Some((count, value)) = self.repeat(&mut iter)? {
            self.ctx.vector_variable_assign_array(&a, &count, &value)?;
            *first = iter;
            return Ok(Some(()));
        }
        Err(expectation_failure(iter, iter, "alternative"))
    }

    /// 2120 and 2136 `(kw["repeat"] > "(" > additive_expression(_r1) > "," > conditional_expression(_r1) > ")")`
    fn repeat(&self, first: &mut usize) -> PResult<(Expr, Expr)> {
        let mut iter = *first;
        if !self.kw(&mut iter, "repeat")? {
            return Ok(None);
        }
        self.expect_char(&mut iter, "(")?;
        let count = self.expect(&mut iter, "additive_expression", Self::additive_expression)?;
        self.expect_char(&mut iter, ",")?;
        let value = self.expect(&mut iter, "conditional_expression", Self::conditional_expression)?;
        self.expect_char(&mut iter, ")")?;
        *first = iter;
        Ok(Some((count, value)))
    }

    /// 2124-2138 `new_variable_statement`
    fn new_variable_statement(&self, first: &mut usize) -> PResult<()> {
        let mut iter = *first;
        // (kw["local"][_a = false] | kw["global"][_a = true])
        let global_variable = if self.kw(&mut iter, "local")? {
            false
        } else if self.kw(&mut iter, "global")? {
            true
        } else {
            return Ok(None);
        };
        // > identifier[px::bind(&MyContext::new_old_variable, _r1, _a, _1, _b)] > lit('=')
        let name = self.expect(&mut iter, "identifier", Self::identifier)?;
        let b = self.ctx.new_old_variable(self.src, global_variable, name)?;
        self.expect_char(&mut iter, "=")?;
        // Consumes also '(' conditional_expression ')', that means enclosing an expression into braces makes it a single value vector initializer.
        if let Some(il) = self.initializer_list(&mut iter)? {
            self.ctx.vector_variable_new_from_initializer_list(global_variable, &b, &il)?;
            *first = iter;
            return Ok(Some(()));
        }
        // 2130-2132: the copy of a whole vector variable is commented out in Snapmaker Orca. OrcaSlicer 2454-2457:
        // process it before conditional_expression, as conditional_expression requires a vector reference to be augmented with an index.
        // Only process such variable references, which return a naked vector variable.
        if self.ctx.language == Language::Orca {
            let mut it = iter;
            self.skip_over(&mut it)?;
            if self.ctx.could_be_vector_variable_reference(&b) {
                if let Some(rhs) = self.variable_reference(&mut it)? {
                    if self.ctx.vector_variable_new_from_copy(global_variable, &b, &rhs)? {
                        *first = it;
                        return Ok(Some(()));
                    }
                }
            }
        }
        if let Some(value) = self.conditional_expression(&mut iter)? {
            self.ctx.scalar_variable_new_from_scalar_expression(global_variable, &b, &value)?;
            *first = iter;
            return Ok(Some(()));
        }
        if let Some((count, value)) = self.repeat(&mut iter)? {
            self.ctx.vector_variable_new_from_array(global_variable, &b, &count, &value)?;
            *first = iter;
            return Ok(Some(()));
        }
        Err(expectation_failure(iter, iter, "alternative"))
    }

    /// 2139-2145 `initializer_list`
    fn initializer_list(&self, first: &mut usize) -> PResult<Vec<Expr>> {
        let mut iter = *first;
        if !self.lit(&mut iter, "(")? {
            return Ok(None);
        }
        let mut val = Vec::new();
        // 1517-1522 `static void initializer_list_append(std::vector<expr> &list, expr &param)`
        let append = |list: &mut Vec<Expr>, param: Expr| {
            if !param.is_empty() {
                // not skipping
                list.push(param);
            }
        };
        if !self.lit(&mut iter, ")")? {
            let Some(value) = self.conditional_expression(&mut iter)? else {
                return Err(expectation_failure(iter, iter, "alternative"));
            };
            append(&mut val, value);
            loop {
                let mut it = iter;
                if !self.lit(&mut it, ",")? {
                    break;
                }
                append(&mut val, self.expect(&mut it, "conditional_expression", Self::conditional_expression)?);
                iter = it;
            }
            self.expect_char(&mut iter, ")")?;
        }
        *first = iter;
        Ok(Some(val))
    }

    /// 2147-2176 `unary_expression`, with 1834-1918 `struct FactorActions`
    fn unary_expression(&self, first: &mut usize) -> PResult<Expr> {
        let mut iter = *first;
        // iter_pos[px::bind(&FactorActions::set_start_pos, _1, _val)]
        let start_pos = self.iter_pos(&mut iter)?;
        // FactorActions::int_, double_ and bool_: in a block to be skipped the value stays empty.
        let literal = |data: Data, end_pos: usize| {
            if self.ctx.skipping() {
                Expr::with(Data::Empty, (start_pos, start_pos))
            } else {
                Expr::with(data, (start_pos, end_pos))
            }
        };
        let val = 'alternatives: {
            // variable_reference(_r1) [variable_value(_r1, _1, _val)]
            if let Some(opt) = self.variable_reference(&mut iter)? {
                let mut val = Expr::new();
                self.ctx.variable_value(self.src, &opt, &mut val)?;
                break 'alternatives val;
            }
            // | (lit('(') > conditional_expression(_r1) > ')' > iter_pos) [FactorActions::expr_(_1, _2, _val)]
            let mut it = iter;
            if self.lit(&mut it, "(")? {
                let value = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
                self.expect_char(&mut it, ")")?;
                let end_pos = self.iter_pos(&mut it)?;
                iter = it;
                break 'alternatives Expr { it_range: (start_pos, end_pos), ..value };
            }
            // | (lit('-') > unary_expression(_r1)) [FactorActions::minus_(_1, _val)]
            let mut it = iter;
            if self.lit(&mut it, "-")? {
                let value = self.expect(&mut it, "unary_expression", Self::unary_expression)?;
                iter = it;
                break 'alternatives value.unary_minus(start_pos)?;
            }
            // | (lit('+') > unary_expression(_r1) > iter_pos) [FactorActions::expr_(_1, _2, _val)]
            let mut it = iter;
            if self.lit(&mut it, "+")? {
                let value = self.expect(&mut it, "unary_expression", Self::unary_expression)?;
                let end_pos = self.iter_pos(&mut it)?;
                iter = it;
                break 'alternatives Expr { it_range: (start_pos, end_pos), ..value };
            }
            // | ((kw["not"] | '!') > unary_expression(_r1) > iter_pos) [FactorActions::not_(_1, _val)]
            let mut it = iter;
            if self.kw(&mut it, "not")? || self.lit(&mut it, "!")? {
                let value = self.expect(&mut it, "unary_expression", Self::unary_expression)?;
                self.iter_pos(&mut it)?;
                iter = it;
                break 'alternatives value.unary_not(start_pos)?;
            }
            // | (kw["min"] > '(' > conditional_expression(_r1) [_val = _1] > ',' > conditional_expression(_r1) > ')') [min(_val, _2)]
            // and "max", "random"
            for name in ["min", "max", "random"] {
                let mut it = iter;
                if self.kw(&mut it, name)? {
                    let (mut val, param2) = self.two_parameters(&mut it)?;
                    self.expect_char(&mut it, ")")?;
                    match name {
                        "min" => Expr::function_2params(&mut val, &param2, Function2ParamsType::Min)?,
                        "max" => Expr::function_2params(&mut val, &param2, Function2ParamsType::Max)?,
                        _ => self.ctx.random(&mut val, &param2)?,
                    }
                    iter = it;
                    break 'alternatives val;
                }
            }
            // | (kw["digits"] > '(' > conditional_expression(_r1) [_val = _1] > ',' > conditional_expression(_r1) > optional_parameter(_r1))
            //       [digits<false>(_val, _2, _3)]
            // and "zdigits", digits<true>
            for (name, leading_zeros) in [("digits", false), ("zdigits", true)] {
                let mut it = iter;
                if self.kw(&mut it, name)? {
                    let (mut val, param2) = self.two_parameters(&mut it)?;
                    let param3 = self.expect(&mut it, "optional_parameter", Self::optional_parameter)?;
                    Expr::digits(&mut val, &param2, &param3, leading_zeros)?;
                    iter = it;
                    break 'alternatives val;
                }
            }
            if self.ctx.language == Language::Orca {
                // OrcaSlicer 2484 | (kw["filament_change"] > '(' > conditional_expression(_r1) > ')') [filament_change(_r1, _1)]
                let mut it = iter;
                if self.kw(&mut it, "filament_change")? {
                    self.expect_char(&mut it, "(")?;
                    let value = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
                    self.expect_char(&mut it, ")")?;
                    self.ctx.filament_change(&value)?;
                    iter = it;
                    break 'alternatives Expr::with(Data::Empty, (start_pos, start_pos));
                }
                // 2489-2490 | (kw["regex_replace"] > '(' > conditional_expression(_r1) [_val = _1] > ',' > regular_expression > ','
                //       > conditional_expression(_r1) > ')') [regex_replace(_r1, _val, _2, _3)]
                let mut it = iter;
                if self.kw(&mut it, "regex_replace")? {
                    self.expect_char(&mut it, "(")?;
                    let mut val = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
                    self.expect_char(&mut it, ",")?;
                    let pattern = self.expect(&mut it, "regular_expression", Self::regular_expression)?;
                    self.expect_char(&mut it, ",")?;
                    let replacement = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
                    self.expect_char(&mut it, ")")?;
                    // 1882-1886: the replacement may put a deferred tag into the result.
                    Expr::regex_replace(&mut val, self.src, pattern, &replacement)?;
                    self.ctx.mark_deferred(&mut val);
                    iter = it;
                    break 'alternatives val;
                }
            }
            // | (kw["int"] > '(' > conditional_expression(_r1) > ')') [FactorActions::to_int(_1, _val)]
            // | (kw["round"] > '(' > conditional_expression(_r1) > ')') [FactorActions::round(_1, _val)]
            // and OrcaSlicer's "ceil" and "floor", 2493-2494
            let integer_functions: &[&str] = match self.ctx.language {
                Language::Snapmaker => &["int", "round"],
                Language::Orca => &["int", "round", "ceil", "floor"],
            };
            for &name in integer_functions {
                let mut it = iter;
                if self.kw(&mut it, name)? {
                    self.expect_char(&mut it, "(")?;
                    let value = self.expect(&mut it, "conditional_expression", Self::conditional_expression)?;
                    self.expect_char(&mut it, ")")?;
                    iter = it;
                    break 'alternatives match name {
                        "int" => value.unary_integer(start_pos)?,
                        "round" => value.round(start_pos)?,
                        "ceil" => value.ceil(start_pos)?,
                        _ => value.floor(start_pos)?,
                    };
                }
            }
            // | (kw["is_nil"] > '(' > variable_reference(_r1) > ')') [is_nil_test(_r1, _1, _val)]
            let mut it = iter;
            if self.kw(&mut it, "is_nil")? {
                let opt = self.variable_parameter(&mut it)?;
                iter = it;
                let mut val = Expr::new();
                self.ctx.is_nil_test(&opt, &mut val)?;
                break 'alternatives val;
            }
            // | (kw["one_of"] > '(' > one_of(_r1) > ')') [_val = _1]
            let mut it = iter;
            if self.kw(&mut it, "one_of")? {
                self.expect_char(&mut it, "(")?;
                let val = self.expect(&mut it, "one_of", Self::one_of)?;
                self.expect_char(&mut it, ")")?;
                iter = it;
                break 'alternatives val;
            }
            // | (kw["empty"] > '(' > variable_reference(_r1) > ')') [is_vector_empty(_r1, _1, _val)]
            // | (kw["size"] > '(' > variable_reference(_r1) > ')') [vector_size(_r1, _1, _val)]
            for name in ["empty", "size"] {
                let mut it = iter;
                if self.kw(&mut it, name)? {
                    let opt = self.variable_parameter(&mut it)?;
                    iter = it;
                    let mut val = Expr::with(Data::Empty, opt.it_range);
                    if !self.ctx.skipping() {
                        let size = self.ctx.vector_size(&opt, name)?;
                        val.data = if name == "empty" { Data::Bool(size == 0) } else { Data::Int(size as i32) };
                    }
                    break 'alternatives val;
                }
            }
            // | (kw["interpolate_table"] > '(' > interpolate_table(_r1) > ')') [_val = _1]
            let mut it = iter;
            if self.kw(&mut it, "interpolate_table")? {
                self.expect_char(&mut it, "(")?;
                // 2200 gives the rule interpolate_table the name meant for interpolate_table_list.
                let val = self.expect(&mut it, "interpolate_table_list", Self::interpolate_table)?;
                self.expect_char(&mut it, ")")?;
                iter = it;
                break 'alternatives val;
            }
            // | (strict_double > iter_pos) [FactorActions::double_(_r1, _1, _2, _val)]
            let mut it = iter;
            self.skip_over(&mut it)?;
            if let Some(value) = real_impl_parse(self.src, &mut it) {
                let end_pos = self.iter_pos(&mut it)?;
                iter = it;
                break 'alternatives literal(Data::Double(value), end_pos);
            }
            // | (int_ > iter_pos) [FactorActions::int_(_r1, _1, _2, _val)]
            let mut it = iter;
            self.skip_over(&mut it)?;
            if let Some(value) = extract_int_i32(self.src, &mut it) {
                let end_pos = self.iter_pos(&mut it)?;
                iter = it;
                break 'alternatives literal(Data::Int(value), end_pos);
            }
            // | (kw[bool_] > iter_pos) [FactorActions::bool_(_r1, _1, _2, _val)]
            for (name, value) in [("true", true), ("false", false)] {
                let mut it = iter;
                if self.kw(&mut it, name)? {
                    let end_pos = self.iter_pos(&mut it)?;
                    iter = it;
                    break 'alternatives literal(Data::Bool(value), end_pos);
                }
            }
            // | raw[lexeme['"' > *((utf8char - char_('\\') - char_('"')) | ('\\' > char_)) > '"']] [FactorActions::string_(_r1, _1, _val)]
            self.skip_over(&mut iter)?;
            if let Some(it_range) = self.quoted(&mut iter, b'"')? {
                break 'alternatives Expr::with(if self.ctx.skipping() { Data::Empty } else { self.unescape(it_range)? }, it_range);
            }
            return Ok(None);
        };
        *first = iter;
        Ok(Some(val))
    }

    /// `> '(' > conditional_expression(_r1) [_val = _1] > ',' > conditional_expression(_r1)`
    fn two_parameters(&self, it: &mut usize) -> TResult<(Expr, Expr)> {
        self.expect_char(it, "(")?;
        let param1 = self.expect(it, "conditional_expression", Self::conditional_expression)?;
        self.expect_char(it, ",")?;
        let param2 = self.expect(it, "conditional_expression", Self::conditional_expression)?;
        Ok((param1, param2))
    }

    /// `> '(' > variable_reference(_r1) > ')'`
    fn variable_parameter(&self, it: &mut usize) -> TResult<OptWithPos<'c>> {
        self.expect_char(it, "(")?;
        let opt = self.expect(it, "variable reference", Self::variable_reference)?;
        self.expect_char(it, ")")?;
        Ok(opt)
    }

    /// `lexeme[q > *((utf8char - char_('\\') - char_(q)) | ('\\' > char_)) > q]`: the body of the string literal and of
    /// `regular_expression`, from the opening to past the closing delimiter.
    fn quoted(&self, first: &mut usize, q: u8) -> PResult<IteratorRange> {
        let begin = *first;
        if self.src.get(begin) != Some(&q) {
            return Ok(None);
        }
        let mut it = begin + 1;
        while let Some(&c) = self.src.get(it) {
            if c == q {
                break;
            }
            if c == b'\\' {
                // ('\\' > char_)
                it += 1;
                if it == self.src.len() {
                    return Err(expectation_failure(it, it, "char"));
                }
                it += 1;
            } else {
                Utf8CharSkipperParser::parse(self.src, &mut it)?;
            }
        }
        if it == self.src.len() {
            return Err(expectation_failure(it, it, "literal-char"));
        }
        *first = it + 1;
        Ok(Some((begin, it + 1)))
    }

    /// 1863-1903, in `FactorActions::string_`: unescape the string, UTF-8 safe.
    fn unescape(&self, it_range: IteratorRange) -> TResult<Data> {
        let text = &self.src[it_range.0 + 1..it_range.1 - 1];
        let mut s = Vec::with_capacity(text.len());
        let mut it = 0;
        while it < text.len() {
            let mut c = text[it];
            if c == b'\\' {
                it += 1;
                c = match text[it] {
                    b'r' => b'\r',
                    b'n' => b'\n',
                    b'"' => b'"',
                    b'\\' => b'\\',
                    _ => {
                        let at = it_range.0 + 1 + it;
                        return Err(MyContext::throw_exception("Invalid escape sequence", (at - 1, at + 1)));
                    }
                };
            }
            s.push(c);
            it += 1;
        }
        Ok(Data::Str(String::from_utf8_lossy(&s).into_owned()))
    }

    /// 2178-2179 `one_of = (unary_expression(_r1)[_a = _1] > one_of_list(_r1, _a))[_val = _2]`
    fn one_of(&self, first: &mut usize) -> PResult<Expr> {
        let mut iter = *first;
        let Some(a) = self.unary_expression(&mut iter)? else {
            return Ok(None);
        };
        let val = self.one_of_list(&mut iter, &a)?;
        *first = iter;
        Ok(Some(val))
    }

    /// 2180-2191 `one_of_list`: the rule always matches.
    fn one_of_list(&self, first: &mut usize, match_: &Expr) -> TResult<Expr> {
        let mut iter = *first;
        // eps[px::bind(&expr::one_of_test_init, _val)]
        self.skip_over(&mut iter)?;
        let mut val = Expr::new();
        val.data = Data::Bool(false);
        if self.lit(&mut iter, ",")? {
            loop {
                let mut it = iter;
                if let Some(pattern) = self.unary_expression(&mut it)? {
                    Expr::one_of_test(match_, &pattern, &mut val, false)?;
                } else if self.lit(&mut it, "~")? {
                    let pattern = self.expect(&mut it, "unary_expression", Self::unary_expression)?;
                    Expr::one_of_test(match_, &pattern, &mut val, true)?;
                } else if let Some(pattern) = self.regular_expression(&mut it)? {
                    Expr::one_of_test_regex(match_, self.src, pattern, &mut val)?;
                } else {
                    break;
                }
                self.lit(&mut it, ",")?;
                iter = it;
            }
        } else {
            // | eps
            self.skip_over(&mut iter)?;
        }
        *first = iter;
        Ok(val)
    }

    /// 2193-2195 `interpolate_table = (unary_expression(_r1)[_a = _1] > ',' > interpolate_table_list(_r1, _a))
    /// [InterpolateTableContext::evaluate(_a, _2, _val)]`
    fn interpolate_table(&self, first: &mut usize) -> PResult<Expr> {
        let mut iter = *first;
        let Some(a) = self.unary_expression(&mut iter)? else {
            return Ok(None);
        };
        self.expect_char(&mut iter, ",")?;
        let table = self.interpolate_table_list(&mut iter, &a)?;
        let mut val = Expr::new();
        interpolate_table_evaluate(&a, &table, &mut val, self.ctx.language)?;
        *first = iter;
        Ok(Some(val))
    }

    /// 2196-2199 `interpolate_table_list`: the rule always matches.
    fn interpolate_table_list(&self, first: &mut usize, x: &Expr) -> TResult<Vec<TableItem>> {
        let mut iter = *first;
        // eps[px::bind(&InterpolateTableContext::init, _r2)], 1633-1638
        self.skip_over(&mut iter)?;
        if !x.is_empty() {
            x.throw_if_not_numeric("Interpolation value must be a number.")?;
        }
        // *(( lit('(') > unary_expression(_r1) > ',' > unary_expression(_r1) > ')' ) [add_pair(_1, _2, _val)] >> -lit(','))
        let mut table = Vec::new();
        loop {
            let mut it = iter;
            if !self.lit(&mut it, "(")? {
                break;
            }
            let x = self.expect(&mut it, "unary_expression", Self::unary_expression)?;
            self.expect_char(&mut it, ",")?;
            let y = self.expect(&mut it, "unary_expression", Self::unary_expression)?;
            self.expect_char(&mut it, ")")?;
            // 1639-1647 `static void add_pair(const expr &x, const expr &y, InterpolateTableContext &table)`
            if !x.is_empty() {
                x.throw_if_not_numeric("X value of a table point must be a number.")?;
                y.throw_if_not_numeric("Y value of a table point must be a number.")?;
                table.push(TableItem { x: x.as_d(), it_range_x: x.it_range, y: y.as_d() });
            }
            self.lit(&mut it, ",")?;
            iter = it;
        }
        *first = iter;
        Ok(table)
    }

    /// 2202-2206 `optional_parameter`
    fn optional_parameter(&self, first: &mut usize) -> PResult<Expr> {
        let mut iter = *first;
        // iter_pos[px::bind(&FactorActions::set_start_pos, _1, _val)]
        let start_pos = self.iter_pos(&mut iter)?;
        if self.lit(&mut iter, ")")? {
            *first = iter;
            return Ok(Some(Expr::with(Data::Empty, (start_pos, start_pos))));
        }
        if self.lit(&mut iter, ",")? {
            let val = self.expect(&mut iter, "conditional_expression", Self::conditional_expression)?;
            self.expect_char(&mut iter, ")")?;
            *first = iter;
            return Ok(Some(val));
        }
        Ok(None)
    }

    /// 2208-2215 `variable_reference`
    fn variable_reference(&self, first: &mut usize) -> PResult<OptWithPos<'c>> {
        let mut iter = *first;
        // variable(_r1)[_a=_1]; 2217 `variable = identifier[resolve_variable(_r1, _1, _val)]`
        let Some(name) = self.identifier(&mut iter)? else {
            return Ok(None);
        };
        let a = self.ctx.resolve_variable(self.src, name)?;
        // ('[' > additive_expression(_r1)[evaluate_index(_1, _b)] > ']' > iter_pos) [store_variable_index(_r1, _a, _b, _2, _val)]
        let mut it = iter;
        let val = if self.lit(&mut it, "[")? {
            let mut b = 0;
            let index = self.expect(&mut it, "additive_expression", Self::additive_expression)?;
            MyContext::evaluate_index(&index, &mut b)?;
            self.expect_char(&mut it, "]")?;
            self.iter_pos(&mut it)?;
            iter = it;
            self.ctx.store_variable_index(a, b)?
        } else {
            // | eps[_val=_a]
            self.skip_over(&mut iter)?;
            a
        };
        *first = iter;
        Ok(Some(val))
    }

    /// 2220 `regular_expression = raw[lexeme['/' > *((utf8char - char_('\\') - char_('/')) | ('\\' > char_)) > '/']]`
    fn regular_expression(&self, first: &mut usize) -> PResult<IteratorRange> {
        self.skip_over(first)?;
        self.quoted(first, b'/')
    }
}

/// 2342-2352 `static std::string process_macro(const std::string &templ, client::MyContext &context)`
pub fn process_macro(templ: &str, ctx: MacroContext<'_>, language: Language) -> Result<String, PlaceholderParserException> {
    let context = MyContext {
        external_config: ctx.external_config,
        config: ctx.config,
        config_override: ctx.config_override,
        config_outputs: ctx.config_outputs.map(RefCell::new),
        global_config: ctx.global_config.map(RefCell::new),
        config_local: RefCell::new(DynamicConfig::new()),
        current_extruder_id: Cell::new(ctx.current_extruder_id),
        context_data: ctx.context_data.map(RefCell::new),
        just_boolean_expression: ctx.just_boolean_expression,
        error_message: RefCell::new(String::new()),
        m_depth_suppressed: Cell::new(0),
        language,
        deferred_tags: ctx.deferred_tags.filter(|_| language == Language::Orca),
    };
    let src = templ.as_bytes();
    // phrase_parse(templ.begin(), templ.end(), g_macro_processor_instance(&context), client::skipper{}, output);
    let mut output = String::new();
    let result = match (MacroProcessor { src, ctx: &context }).start(&mut 0) {
        Ok(text) => {
            output = text.unwrap_or_default();
            Ok(())
        }
        // qi::on_error<qi::fail>(start, px::bind(&MyContext::process_error_message, _r1, _4, _1, _2, _3));
        Err(Throw::ExpectationFailure { first, tag, .. }) => context.process_error_message(&tag, src, first),
        Err(other) => Err(other),
    };
    if let Err(Throw::Exception(e)) = result {
        return Err(e);
    }
    let error_message = context.error_message.into_inner();
    if !error_message.is_empty() {
        // process_error_message ends the message with a line end.
        return Err(PlaceholderParserException::PlaceholderParserError(error_message));
    }
    Ok(output)
}
