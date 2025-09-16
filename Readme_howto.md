
## initiate git

- open bash in the folder which need to be turned into a repo
- initialize git

  - ```git init```
  - ```git add .```
  - ```git commit -m "Initial commit```
- create remote and link to local
  - ```gh repo create my-repo-name --public --source=. --remote=origin --push```
- add to existing project as submodule
  - ```git submodule add https://github.com/edolis/ED_ota.git lib/git_ED_OTA```