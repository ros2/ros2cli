@{
import json

# TOML basic strings share their escape sequences with JSON strings, but TOML also
# requires U+007F to be escaped.
author = json.dumps(f'{maintainer_name} <{maintainer_email}>', ensure_ascii=False)
author = author.replace('\x7f', '\\u007f')
}@
[package]
name = "@project_name"
version = "0.0.1"
authors = [@author]
edition = "2021"

[[bin]]
name = "@project_name"
path = "src/main.rs"

[dependencies]
anyhow = {version = "1", features = ["backtrace"]}
rclrs = "*"

# This specific version is compatible with Rust 1.75
backtrace = "=0.3.74"

@[if dependencies]@
@[  for dep in dependencies]@
@dep = "*"
@[  end for]@
@[else]@
# uncomment the following section in order to fill in
# further dependencies manually.
# <dependency> = "*" 
@[end if]@
