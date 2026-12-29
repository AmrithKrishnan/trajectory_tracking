"""Entry point. Start with `path-lab`. Each page is one function in its own file."""

import streamlit as st

from path_tracking_lab.ui import explore

st.set_page_config(page_title="Path tracking lab", layout="wide", initial_sidebar_state=440)
st.navigation([st.Page(explore.page, title="Explore", url_path="explore")]).run()
