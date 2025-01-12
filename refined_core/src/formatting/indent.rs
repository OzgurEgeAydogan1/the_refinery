pub fn indent_lines(input: &str, num_indents: usize) -> String {
    let indent = " ".repeat(num_indents);
    let mut out = input
        .lines()
        .map(|line| format!("{}{}", indent, line))
        .collect::<Vec<String>>()
        .join("\n");
    out.push('\n');
    out
}
