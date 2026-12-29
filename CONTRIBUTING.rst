============
Contributing
============

Contributions are welcome, and credit will always be given.

Types of Contributions
----------------------

Report Bugs or Ask for Features via Issues
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Report bugs, ask for new features, or raise concerns by filing an
`Issue via our GitHub
repo <https://github.com/NeoGeographyToolkit/StereoPipeline/issues>`_.


Fix Bugs or Implement Features
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Look through the GitHub Issues for bugs to fix or features to
implement. Most pull requests should be based on an Issue. For a topic
not yet covered, file an Issue first, to get feedback while working on
the pull request.

Write Documentation
~~~~~~~~~~~~~~~~~~~

ASP could use more documentation, in the official docs, blog posts,
articles, and such.

Submit Feedback
~~~~~~~~~~~~~~~

The best way to send feedback is to file an `Issue
<https://github.com/NeoGeographyToolkit/StereoPipeline/issues>`_.

Get Started!
------------

First build ASP from source, following the INSTALLGUIDE.rst file or
the Installation chapter of the documentation.

1. Fork the `StereoPipeline` repo on GitHub.

2. Clone the fork locally::

    $ git clone git@github.com:your_name_here/StereoPipeline.git

3. Create a branch for local development::

    $ git checkout -b name-of-your-bugfix-or-feature

   Make the changes locally.

4. Check that the changes pass a run of `make gtest_all` (note that
   the unit tests have been broken recently, so this won't work).

5. Commit the changes and push the branch to GitHub::

    $ git add .
    $ git commit -m "Your detailed description of your changes."
    $ git push origin name-of-your-bugfix-or-feature

6. Submit a `pull request <https://github.com/NeoGeographyToolkit/StereoPipeline/pulls>`_.


Pull Request Guidelines
-----------------------

A pull request should meet these guidelines:

1. The pull request should include tests.
2. If the pull request adds functionality, the docs should be updated. 
   Add the feature to the list in NEWS.rst and potentially update the
   README.rst or other documentation files.

What to expect
--------------

ASP development is neither continuous nor fully funded. A PR (pull
request) may not get evaluated or integrated. If so, we will say that
in the PR.

For large contributions, the author or employer will likely retain
the copyright but release the contribution under an open-source
license. It must be compatible with the Apache-2 license of ASP, so
that the contribution can be redistributed with ASP, with credit.
Contact us about such a contribution to get the details right.

For smaller contributions, where the author or employer is not
concerned about retaining copyright (credit is still given), a
Contributor License Agreement (CLA) must be filled out before the PR
is accepted. The CLA assigns the copyright of the contribution to
NASA, so that our NASA copyright statement remains true:

    Copyright (c) YEAR, United States Government as represented by the 
    Administrator of the National Aeronautics and Space Administration.
    All rights reserved.

There is an `Individual CLA <https://github.com/NeoGeographyToolkit/StereoPipeline/blob/master/docs/ASP_Individual_CLA.pdf>`_ and a `Corporate CLA
<https://github.com/NeoGeographyToolkit/StereoPipeline/blob/master/docs/ASP_Corporate_CLA.pdf>`_.

ASP People
----------

- An ASP **Contributor** is any individual creating or commenting
  on an issue or pull request.  Anyone who has authored a PR that was
  merged should be listed in the AUTHORS.rst file.  

- An ASP **Committer** is a subset of contributors, typically NASA
  employees or contractors, who have been given write access to the
  repository.
