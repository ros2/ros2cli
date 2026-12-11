# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from typing import Optional

from argcomplete import CompletionFinder


def quote_yaml_prototype(yaml_snippet: str) -> str:
    r"""
    Wrap a YAML prototype in single quotes for shell completion.

    Single quotes inside the snippet (for example the empty string in
    ``name: ''``) are escaped as ``'\''`` so the shell passes them
    through instead of ending the quoted argument early.
    """
    return "'" + yaml_snippet.replace("'", "'\\''") + "'"


def _is_yaml_prototype(completion: str) -> bool:
    # Prototype completers return the YAML snippet wrapped in single
    # quotes so the shell treats it as a single argument.
    return len(completion) >= 2 and completion[0] == "'" and completion[-1] == "'"


class YamlCompletionFinder(CompletionFinder):
    """
    Completion finder that keeps quoted YAML prototypes usable.

    argcomplete's default quoting escapes the quotes, spaces and newlines
    of a YAML prototype, which makes the completed command unusable.
    Prototypes are therefore returned as-is when the user has not opened
    a quote. If the user already opened a single or double quote, the
    prototype's own surrounding single quotes are dropped (the user's
    quote provides the quoting) and the remaining content is escaped
    for that quote context by the default implementation. All other
    completions (options, names, types) keep the default quoting.
    """

    def quote_completions(
        self, completions: list[str],
            cword_prequote: str, last_wordbreak_pos: Optional[int]) -> list[str]:
        if not any(_is_yaml_prototype(c) for c in completions):
            return super().quote_completions(
                completions, cword_prequote, last_wordbreak_pos)

        # Quote the non-prototype completions together so argcomplete
        # does not append a trailing space to each of them.
        others = [c for c in completions if not _is_yaml_prototype(c)]
        append_space = self.append_space
        self.append_space = False
        try:
            quoted_others = iter(super().quote_completions(
                others, cword_prequote, last_wordbreak_pos))
        finally:
            self.append_space = append_space

        quoted = []
        for completion in completions:
            if not _is_yaml_prototype(completion):
                quoted.append(next(quoted_others))
            elif cword_prequote:
                # The user already opened a quote; drop the prototype's
                # own quotes and escape the YAML for that context.
                unquoted = completion[1:-1].replace("'\\''", "'")
                quoted.extend(super().quote_completions(
                    [unquoted], cword_prequote, None))
            else:
                quoted.append(completion)
        return quoted
